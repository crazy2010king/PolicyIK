"""tests/test_fetch_upstream.py —— T06：上游资产 commit 锁定与离线归档

覆盖（正例）
  - versions.lock:upstream 两个 commit 为 40 位 hex，且与 third_party/MANIFEST.yaml 一致
  - MANIFEST 每个条目 sha256 为 64 位 hex、文件名字段齐全
  - versions.lock:upstream.*.archive.sha256 与 MANIFEST 一致
  - 归档存在时，`tools/fetch_upstream.py --verify` 退出码 0

覆盖（负例）
  - 归档缺失时 `--verify` 必须非零退出并给出明确失败信息（不得静默通过）
  - 归档被篡改（内容改一个字节）时 `--verify` 必须报 sha256 不匹配并非零退出
  - MANIFEST 缺失 / 条目缺 sha256 → 校验器必须失败
"""

from __future__ import annotations

import hashlib
import re
import shutil
import subprocess
import sys
from pathlib import Path

import pytest
import yaml

REPO_ROOT = Path(__file__).resolve().parents[1]
LOCK_PATH = REPO_ROOT / "versions.lock"
MANIFEST_PATH = REPO_ROOT / "third_party" / "MANIFEST.yaml"
ARCHIVE_DIR = REPO_ROOT / "third_party" / "archives"
TOOL = REPO_ROOT / "tools" / "fetch_upstream.py"

HEX40 = re.compile(r"^[0-9a-f]{40}$")
HEX64 = re.compile(r"^[0-9a-f]{64}$")

EXPECTED_ASSETS = {"rm_models", "two_finger_gripper"}


# ── fixtures ─────────────────────────────────────────────────────────────
@pytest.fixture(scope="module")
def lock() -> dict:
    with LOCK_PATH.open("r", encoding="utf-8") as fh:
        return yaml.safe_load(fh)


@pytest.fixture(scope="module")
def manifest() -> dict:
    assert MANIFEST_PATH.exists(), f"缺少清单 {MANIFEST_PATH}（需运行 tools/fetch_upstream.py）"
    with MANIFEST_PATH.open("r", encoding="utf-8") as fh:
        return yaml.safe_load(fh)


@pytest.fixture(scope="module")
def manifest_assets(manifest) -> dict:
    return {a["name"]: a for a in manifest["assets"]}


def run_tool(*args, cwd=None):
    return subprocess.run(
        [sys.executable, str(TOOL), *args],
        cwd=str(cwd or REPO_ROOT),
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=True,
        timeout=300,
    )


def _git_ignored(relative_path: str) -> bool:
    """该路径是否被 .gitignore 忽略（行为级判定，不靠读规则文本）。"""
    proc = subprocess.run(
        ["git", "check-ignore", "-q", "--no-index", relative_path],
        cwd=str(REPO_ROOT),
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=True,
    )
    return proc.returncode == 0


# ── versions.lock ↔ MANIFEST 一致性 ───────────────────────────────────────
def test_upstream_commits_are_40_hex(lock):
    upstream = lock["upstream"]
    assert set(upstream) == EXPECTED_ASSETS
    for name, spec in upstream.items():
        assert HEX40.match(spec["commit"]), f"{name}: commit 不是 40 位 hex: {spec['commit']}"


def test_manifest_asset_names_match_lock(lock, manifest_assets):
    assert set(manifest_assets) == set(lock["upstream"])


def test_manifest_commits_match_lock(lock, manifest_assets):
    for name, spec in lock["upstream"].items():
        assert manifest_assets[name]["commit"] == spec["commit"], (
            f"{name}: MANIFEST commit({manifest_assets[name]['commit']}) "
            f"与 versions.lock commit({spec['commit']}) 不一致"
        )


def test_manifest_entries_have_wellformed_sha256(manifest_assets):
    for name, asset in manifest_assets.items():
        sha = asset.get("sha256")
        assert sha, f"{name}: 清单条目缺少 sha256"
        assert HEX64.match(str(sha)), f"{name}: sha256 格式错误: {sha}"
        assert asset.get("archive"), f"{name}: 清单条目缺少 archive 文件名"
        assert isinstance(asset.get("file_count"), int), f"{name}: file_count 必须是整数"
        assert isinstance(asset.get("total_bytes"), int), f"{name}: total_bytes 必须是整数"
        assert asset.get("repo", "").startswith("http"), f"{name}: repo 必须是 http(s) 地址"
        assert asset.get("license"), f"{name}: 清单条目缺少 license 字段"


def test_lock_archive_block_matches_manifest(lock, manifest_assets):
    for name, asset in manifest_assets.items():
        arch = lock["upstream"][name].get("archive")
        assert isinstance(arch, dict), f"{name}: versions.lock 缺少 upstream.*.archive 段"
        assert arch["sha256"] == asset["sha256"], f"{name}: lock/manifest 的 sha256 不一致"
        assert arch["filename"] == asset["archive"], f"{name}: lock/manifest 的归档文件名不一致"


# ── 校验器正例 ───────────────────────────────────────────────────────────
def test_verify_succeeds_when_archives_present():
    if not ARCHIVE_DIR.exists() or not any(ARCHIVE_DIR.glob("*.tar.gz")):
        pytest.skip("归档不存在（本机镜像未建立），跳过正向校验")
    proc = run_tool("--verify")
    assert proc.returncode == 0, f"--verify 失败:\n{proc.stdout}\n{proc.stderr}"
    assert "校验通过" in proc.stdout


# ── 校验器负例 ───────────────────────────────────────────────────────────
def test_verify_fails_when_archive_missing(tmp_path):
    """归档缺失 → 必须非零退出并明确报出缺失路径（不得静默通过）。"""
    empty = tmp_path / "archives"
    empty.mkdir()
    proc = run_tool("--verify", "--archive-dir", str(empty))
    assert proc.returncode != 0, "归档缺失时 --verify 竟返回 0（假绿灯）"
    combined = proc.stdout + proc.stderr
    assert "归档缺失" in combined, f"缺少明确的缺失提示:\n{combined}"
    assert "archives" in combined


def test_verify_detects_tampered_archive(tmp_path):
    """归档内容被改一个字节 → sha256 不匹配 → 非零退出。"""
    if not MANIFEST_PATH.exists():
        pytest.skip("缺少清单")
    tampered_dir = tmp_path / "archives"
    tampered_dir.mkdir()
    manifest = yaml.safe_load(MANIFEST_PATH.read_text(encoding="utf-8"))
    for asset in manifest["assets"]:
        src = ARCHIVE_DIR / asset["archive"]
        if not src.exists():
            pytest.skip("归档不存在，无法构造篡改负例")
        dst = tampered_dir / asset["archive"]
        shutil.copyfile(src, dst)
        data = bytearray(dst.read_bytes())
        data[-1] ^= 0xFF
        dst.write_bytes(bytes(data))
    proc = run_tool("--verify", "--archive-dir", str(tampered_dir))
    assert proc.returncode != 0, "归档被篡改时 --verify 竟返回 0（假绿灯）"
    combined = proc.stdout + proc.stderr
    assert "sha256 不匹配" in combined, f"缺少 sha256 不匹配提示:\n{combined}"


def test_verify_fails_when_manifest_missing(tmp_path):
    proc = run_tool(
        "--verify",
        "--manifest",
        str(tmp_path / "NO_SUCH_MANIFEST.yaml"),
        "--archive-dir",
        str(tmp_path),
    )
    assert proc.returncode != 0, "清单缺失时 --verify 竟返回 0（假绿灯）"
    assert "清单缺失" in (proc.stdout + proc.stderr)


def test_verify_fails_on_malformed_manifest_entry(tmp_path):
    """清单条目缺 sha256 → 校验器必须失败，而不是跳过该项。"""
    bad = tmp_path / "MANIFEST.yaml"
    bad.write_text(
        yaml.safe_dump(
            {"schema_version": 1, "assets": [{"name": "rm_models", "archive": "x.tar.gz"}]},
            allow_unicode=True,
        ),
        encoding="utf-8",
    )
    proc = run_tool("--verify", "--manifest", str(bad), "--archive-dir", str(tmp_path))
    assert proc.returncode != 0, "清单缺 sha256 时 --verify 竟返回 0（假绿灯）"
    assert "缺少 sha256" in (proc.stdout + proc.stderr)


def test_fetch_with_manifest_outside_repo_does_not_raise(tmp_path):
    """回归：``--manifest`` 指向仓库外路径时不得抛 ValueError。

    旧实现用 ``manifest_path.relative_to(REPO_ROOT)`` 渲染日志，仓库外路径会抛
    ``ValueError: '...' is not in the subpath of ...``，把一次成功的抓取变成失败。
    本用例用**本地 git 仓库**当上游（commit 直接写成 40 位 hex ⇒ 不触网），
    完整跑一遍 fetch 路径，断言退出码 0 且清单被写到仓库外。
    """
    src = tmp_path / "src"
    (src / "sub").mkdir(parents=True)
    (src / "sub" / "a.txt").write_bytes(b"hello upstream\n")

    def git(*args):
        return subprocess.run(
            ["git", "-c", "user.email=t@t", "-c", "user.name=t", *args],
            cwd=str(src),
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            text=True,
            check=True,
        )

    git("init", "-q")
    git("add", "-A")
    git("commit", "-qm", "init")
    commit = git("rev-parse", "HEAD").stdout.strip()
    assert HEX40.match(commit)

    lock = tmp_path / "versions.lock"
    lock.write_text(
        "schema_version: 1\n"
        "upstream:\n"
        "  local_asset:\n"
        f'    repo: "{src}"\n'
        f"    ref: {commit}\n"
        f'    commit: "{commit}"\n'
        "    subset: sub/\n",
        encoding="utf-8",
    )

    outside_manifest = tmp_path / "outside" / "MANIFEST.yaml"
    outside_manifest.parent.mkdir(parents=True, exist_ok=True)
    proc = subprocess.run(
        [
            sys.executable,
            str(TOOL),
            "--lock",
            str(lock),
            "--manifest",
            str(outside_manifest),
            "--archive-dir",
            str(tmp_path / "archives"),
            "--workdir",
            str(tmp_path / "work"),
        ],
        cwd=str(REPO_ROOT),
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=True,
        timeout=300,
    )
    combined = proc.stdout + proc.stderr
    assert proc.returncode == 0, f"仓库外 --manifest 抓取失败:\n{combined}"
    assert "not in the subpath of" not in combined, f"仍抛 relative_to 的 ValueError:\n{combined}"
    assert outside_manifest.exists(), "仓库外清单未被写出"
    assert "已写清单" in combined


def test_rel_to_repo_handles_outside_path():
    """rel_to_repo：仓库内路径 → 仓库相对；仓库外路径 → 不抛异常的相对形式。"""
    fu = _load_tool_module()
    inside = fu.rel_to_repo(REPO_ROOT / "third_party" / "MANIFEST.yaml")
    assert "third_party" in inside and not inside.startswith("..")
    outside = fu.rel_to_repo(Path("/tmp/does-not-exist-in-repo/OUT.yaml"))
    assert outside.startswith(".."), f"仓库外路径应渲染为 ../ 形式: {outside}"


# ── 工具自身约束 ─────────────────────────────────────────────────────────
def test_tool_does_not_hardcode_commits():
    """commit / repo / subset 的唯一真相源是 versions.lock，脚本里不得出现第二份。"""
    source = TOOL.read_text(encoding="utf-8")
    for sha in ("cff49bb40f5ed0728505c03bff0e521a0dc21acd", "91f587b1d4efaab235f3d227ee614b28f35060c9"):
        assert sha not in source, f"脚本里硬编码了 commit {sha}（应从 versions.lock 读）"
    assert "RealManRobot" not in source, "脚本里硬编码了上游 repo 地址（应从 versions.lock 读）"


def test_tool_help_mentions_verify_and_ref():
    proc = run_tool("--help")
    assert proc.returncode == 0
    assert "--verify" in proc.stdout
    assert "--ref" in proc.stdout


def test_gitignore_excludes_rm_models_archives_but_vendors_gripper_metadata():
    """归档默认不入 git；但 **可再分发** 的 two_finger_gripper 元数据归档必须入库。

    M002-S00：two_finger_gripper 上游仓库 404（Repository not found），
    它是唯一能保留的离线镜像途径；rm_models（官方网格、许可未明示）仍禁止入库。
    """
    gi = (REPO_ROOT / ".gitignore").read_text(encoding="utf-8")
    # 只看真正的忽略规则（注释行不算）
    rules = {
        ln.strip()
        for ln in gi.splitlines()
        if ln.strip() and not ln.strip().startswith("#")
    }
    assert "third_party/archives/*" in rules
    assert "!third_party/archives/two_finger_gripper-*.tar.gz" in rules
    assert "models/**/meshes/" in rules
    # 清单必须入 git（不能被忽略）
    assert "third_party/MANIFEST.yaml" not in rules
    assert "third_party/" not in rules

    # 行为级断言（比读规则更硬）：rm_models 归档被忽略、夹爪元数据归档不被忽略
    assert _git_ignored("third_party/archives/rm_models-cff49bb40f5e.tar.gz")
    assert not _git_ignored(
        "third_party/archives/two_finger_gripper-91f587b1d4ef-metadata.tar.gz"
    )


def test_vendored_gripper_archive_is_tracked_in_git():
    """已 vendored 的夹爪元数据归档必须真的在 git 索引里（离线镜像存在性）。"""
    import subprocess as sp

    proc = sp.run(
        ["git", "ls-files", "--error-unmatch",
         "third_party/archives/two_finger_gripper-91f587b1d4ef-metadata.tar.gz"],
        cwd=str(REPO_ROOT),
        stdout=sp.PIPE,
        stderr=sp.PIPE,
        text=True,
    )
    assert proc.returncode == 0, (
        "夹爪元数据归档未入库（git ls-files 失败）："
        f"{proc.stdout}\n{proc.stderr}"
    )


def test_manifest_yaml_is_in_git_tracked_scope():
    """MANIFEST.yaml 必须存在且可被 yaml 解析（它是入 git 的凭据）。"""
    assert MANIFEST_PATH.exists()
    data = yaml.safe_load(MANIFEST_PATH.read_text(encoding="utf-8"))
    assert data["assets"]
    # 归档本体默认不入 git（可再分发的夹爪元数据归档除外）
    assert "third_party/archives/*" in (REPO_ROOT / ".gitignore").read_text(encoding="utf-8")


def test_archive_sha256_matches_actual_file_when_present(manifest_assets):
    for name, asset in manifest_assets.items():
        path = ARCHIVE_DIR / asset["archive"]
        if not path.exists():
            pytest.skip(f"{name}: 归档不在本机，跳过逐字节校验")
        h = hashlib.sha256()
        with path.open("rb") as fh:
            for chunk in iter(lambda: fh.read(1 << 20), b""):
                h.update(chunk)
        assert h.hexdigest() == asset["sha256"], f"{name}: 归档实际 sha256 与清单不符"


# ── 元数据归档的可复现性（T01 补充）──────────────────────────────────────
def _load_tool_module():
    import importlib.util

    spec = importlib.util.spec_from_file_location("fu_fetch_upstream", TOOL)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def _make_local_repo(tmp_path: Path) -> tuple[Path, str, bytes]:
    """建一个本地 git 仓库，返回 (repo_dir, blob sha, 内容)。"""
    repo = tmp_path / "repo"
    repo.mkdir()
    content = b"hello upstream\n"
    (repo / "a.txt").write_bytes(content)

    def git(*args):
        return subprocess.run(
            ["git", "-c", "user.email=t@t", "-c", "user.name=t", *args],
            cwd=str(repo),
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            text=True,
            check=True,
        )

    git("init", "-q")
    git("add", "a.txt")
    git("commit", "-q", "-m", "init")
    sha = git("rev-parse", "HEAD:a.txt").stdout.strip()
    return repo, sha, content


def test_resolve_blob_sizes_returns_real_size(tmp_path):
    """大小未知的 blob 必须能取回真实字节数（否则归档 sha256 不可复现）。"""
    fu = _load_tool_module()
    repo, sha, content = _make_local_repo(tmp_path)
    sizes = fu.resolve_blob_sizes(repo, [sha], retries=1)
    assert sizes[sha] == len(content)


def test_resolve_blob_sizes_fails_loudly_on_missing_blob(tmp_path):
    """取不到 blob 大小 → 必须硬失败（SystemExit），不得静默写 0 污染归档 sha。"""
    fu = _load_tool_module()
    repo, _sha, _content = _make_local_repo(tmp_path)
    missing = "0" * 40
    with pytest.raises(SystemExit):
        fu.resolve_blob_sizes(repo, [missing], retries=1)


# ── 上游不可达时的回退（M002-S00）────────────────────────────────────────
def _write_temp_lock(tmp_path: Path, *, redistributable: bool) -> tuple[Path, Path, Path]:
    """构造一套临时 lock/licenses/archives，返回 (lock, licenses, archives)。"""
    import yaml

    archives = tmp_path / "archives"
    archives.mkdir(parents=True, exist_ok=True)
    payload = b"fake metadata archive\n"
    archive = archives / "demo-0123456789ab-metadata.tar.gz"
    archive.write_bytes(payload)
    sha = hashlib.sha256(payload).hexdigest()

    lock = {
        "schema_version": 1,
        "project": "rm75_drake",
        "upstream": {
            "demo": {
                # 故意指向不存在的本地路径 ⇒ 上游不可达（模拟 404）
                "repo": str(tmp_path / "no-such-repo.git"),
                "ref": "main",
                "commit": "0123456789abcdef0123456789abcdef01234567",
                "subset": "metadata-only",
                "archive": {
                    "filename": archive.name,
                    "sha256": sha,
                    "file_count": 1,
                    "total_bytes": len(payload),
                },
            }
        },
    }
    licenses = {
        "schema_version": 1,
        "entries": [
            {
                "name": "demo",
                "version": "commit 0123456789abcdef0123456789abcdef01234567",
                "license": "MIT",
                "source": "https://example.invalid/demo",
                "redistributable": bool(redistributable),
            }
        ],
    }
    lock_path = tmp_path / "versions.lock"
    lic_path = tmp_path / "licenses.yaml"
    lock_path.write_text(yaml.safe_dump(lock, allow_unicode=True, sort_keys=False), "utf-8")
    lic_path.write_text(yaml.safe_dump(licenses, allow_unicode=True, sort_keys=False), "utf-8")
    return lock_path, lic_path, archives


def test_vendored_fallback_returns_entry_when_locked_archive_present(tmp_path):
    """上游不可达 + 资产可再分发 ⇒ 回退到已 vendored 归档（逐字节校验通过）。"""
    fu = _load_tool_module()
    lock_path, lic_path, archives = _write_temp_lock(tmp_path, redistributable=True)
    lock = fu.load_yaml(lock_path)
    asset = fu.collect_assets(lock, fu.load_yaml(lic_path), None, None)[0]
    entry = fu.vendored_fallback(asset, fu._lock_asset_spec(lock, "demo"), archives)
    assert entry is not None, "可再分发资产应能回退到 vendored 归档"
    assert entry["source"] == "vendored"
    assert entry["sha256"] == fu.sha256_file(archives / entry["archive"])
    assert entry["commit"] == lock["upstream"]["demo"]["commit"]


def test_vendored_fallback_rejects_sha_mismatch(tmp_path):
    """vendored 归档字节与锁定版本不符 ⇒ 不得回退（宁可报不可重建）。"""
    fu = _load_tool_module()
    lock_path, lic_path, archives = _write_temp_lock(tmp_path, redistributable=True)
    lock = fu.load_yaml(lock_path)
    asset = fu.collect_assets(lock, fu.load_yaml(lic_path), None, None)[0]
    (archives / "demo-0123456789ab-metadata.tar.gz").write_bytes(b"tampered\n")
    assert fu.vendored_fallback(asset, fu._lock_asset_spec(lock, "demo"), archives) is None


def test_vendored_fallback_refused_for_non_redistributable_asset(tmp_path):
    """许可未明示（rm_models 同类）⇒ 禁止 vendored 回退。"""
    fu = _load_tool_module()
    lock_path, lic_path, archives = _write_temp_lock(tmp_path, redistributable=False)
    lock = fu.load_yaml(lock_path)
    asset = fu.collect_assets(lock, fu.load_yaml(lic_path), None, None)[0]
    assert fu.vendored_fallback(asset, fu._lock_asset_spec(lock, "demo"), archives) is None


def test_fetch_falls_back_to_vendored_when_upstream_unreachable(tmp_path):
    """端到端：上游 404 ⇒ 回退成功 ⇒ 退出码 0 且状态行写明 vendored。"""
    lock_path, lic_path, archives = _write_temp_lock(tmp_path, redistributable=True)
    manifest = tmp_path / "MANIFEST.yaml"
    proc = run_tool(
        "--lock", str(lock_path),
        "--licenses", str(lic_path),
        "--manifest", str(manifest),
        "--archive-dir", str(archives),
        "--workdir", str(tmp_path / "work"),
        "--no-lock-update",
    )
    assert proc.returncode == 0, f"回退应成功：\n{proc.stdout}\n{proc.stderr}"
    assert "vendored" in proc.stdout
    assert "状态汇总" in proc.stdout
    assert manifest.exists(), "回退成功后仍应写出清单"


def test_fetch_reports_unrebuildable_when_no_vendored_allowed(tmp_path):
    """上游不可达且资产不可再分发 ⇒ unrebuildable + 非零退出（不得假装成功）。"""
    lock_path, lic_path, archives = _write_temp_lock(tmp_path, redistributable=False)
    manifest = tmp_path / "MANIFEST.yaml"
    proc = run_tool(
        "--lock", str(lock_path),
        "--licenses", str(lic_path),
        "--manifest", str(manifest),
        "--archive-dir", str(archives),
        "--workdir", str(tmp_path / "work"),
        "--no-lock-update",
    )
    assert proc.returncode != 0, "不可重建必须非零退出"
    assert "unrebuildable" in (proc.stdout + proc.stderr)
    assert not manifest.exists(), "资产不完整时不得覆盖已入库清单"


def test_mirror_argument_overrides_repo(tmp_path):
    """--mirror 资产名=地址 覆盖 versions.lock 里的 repo（上游被删时的镜像途径）。"""
    fu = _load_tool_module()
    mirrors = fu.parse_mirrors(["demo=https://mirror.invalid/demo.git"])
    assert mirrors == {"demo": "https://mirror.invalid/demo.git"}
    lock_path, lic_path, _archives = _write_temp_lock(tmp_path, redistributable=True)
    lock = fu.load_yaml(lock_path)
    asset = fu.collect_assets(lock, fu.load_yaml(lic_path), None, None, mirrors)[0]
    assert asset["repo"] == "https://mirror.invalid/demo.git"
    assert asset["upstream_repo"] != asset["repo"]
