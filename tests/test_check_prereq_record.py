"""tests/test_check_prereq_record.py —— M002-S00：现场前提登记记录的结构化门禁

覆盖
  - 记录缺失 ⇒ 退出码 2（环境未就绪，不是失败）
  - 记录格式违规（缺项 / 状态非法 / pass 无证据）⇒ 退出码 1（真失败）
  - 存在 NEEDS-FIELD 项 ⇒ 退出码 3（未就绪 ⇒ 下游不得开工）
  - 全部 pass ⇒ 退出码 0
  - 仓库内自带的登记模板默认是「全项 NEEDS-FIELD」（不得预填 pass）
  - collect_evidence 的 prereq-field-record 检查把 2/3 记为 SKIP（不是 FAIL）
"""

from __future__ import annotations

import json
import subprocess
import sys
from pathlib import Path

import pytest

REPO_ROOT = Path(__file__).resolve().parents[1]
TOOL = REPO_ROOT / "tools" / "check_prereq_record.py"
RECORD = REPO_ROOT / "docs" / "evidence" / "s00-prereq-record.json"

EXIT_OK = 0
EXIT_FAIL = 1
EXIT_ENV = 2
EXIT_NOT_READY = 3


def run_tool(*args):
    return subprocess.run(
        [sys.executable, str(TOOL), *args],
        cwd=str(REPO_ROOT),
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=True,
        timeout=120,
    )


def _write_record(tmp_path: Path, items) -> Path:
    path = tmp_path / "record.json"
    path.write_text(
        json.dumps(
            {
                "recorded_at": "2026-12-04T18:00:00+0800",
                "operator": "tester",
                "site": "lab",
                "items": items,
            },
            ensure_ascii=False,
        ),
        encoding="utf-8",
    )
    return path


def _all_items(status: str, *, evidence: str = "docs/evidence/x.json"):
    return [
        {"id": f"P-0{i}", "status": status, "evidence": evidence, "note": ""}
        for i in range(1, 8)
    ]


def test_missing_record_is_environment_not_ready(tmp_path):
    proc = run_tool("--record", str(tmp_path / "nope.json"))
    assert proc.returncode == EXIT_ENV
    assert "SKIP" in proc.stderr


def test_all_pass_is_ready(tmp_path):
    record = _write_record(tmp_path, _all_items("pass"))
    proc = run_tool("--record", str(record), "--json")
    assert proc.returncode == EXIT_OK, proc.stderr
    payload = json.loads(proc.stdout)
    assert payload["ready"] is True
    assert payload["unmet"] == []


def test_needs_field_items_mean_not_ready(tmp_path):
    items = _all_items("pass")
    items[2]["status"] = "NEEDS-FIELD"
    items[2]["evidence"] = ""
    record = _write_record(tmp_path, items)
    proc = run_tool("--record", str(record), "--json")
    assert proc.returncode == EXIT_NOT_READY
    payload = json.loads(proc.stdout)
    assert payload["ready"] is False
    assert "P-03" in payload["unmet"]


def test_invalid_status_is_a_real_failure(tmp_path):
    items = _all_items("pass")
    items[0]["status"] = "done-ish"
    record = _write_record(tmp_path, items)
    proc = run_tool("--record", str(record))
    assert proc.returncode == EXIT_FAIL
    assert "状态取值非法" in proc.stderr


def test_pass_without_evidence_is_a_real_failure(tmp_path):
    items = _all_items("pass")
    items[1]["evidence"] = ""
    record = _write_record(tmp_path, items)
    proc = run_tool("--record", str(record))
    assert proc.returncode == EXIT_FAIL
    assert "证据路径" in proc.stderr


def test_missing_item_is_a_real_failure(tmp_path):
    items = _all_items("pass")[:-1]
    record = _write_record(tmp_path, items)
    proc = run_tool("--record", str(record))
    assert proc.returncode == EXIT_FAIL
    assert "缺少前提项" in proc.stderr


def test_repo_template_defaults_to_needs_field():
    """仓库内自带的登记模板不得预填 pass。"""
    data = json.loads(RECORD.read_text(encoding="utf-8"))
    ids = {item["id"] for item in data["items"]}
    assert ids == {f"P-0{i}" for i in range(1, 8)}
    for item in data["items"]:
        assert item["status"] == "NEEDS-FIELD", f"{item['id']} 被预填为 {item['status']}"
        assert not item["evidence"], f"{item['id']} 预填了证据路径"


def test_collect_evidence_prereq_field_record_is_skip_not_fail():
    """collect_evidence 的 prereq-field-record：未就绪（2/3）⇒ SKIP。"""
    import importlib.util

    spec = importlib.util.spec_from_file_location(
        "ce_collect", REPO_ROOT / "scripts" / "collect_evidence.py"
    )
    module = importlib.util.module_from_spec(spec)
    sys.modules["ce_collect"] = module
    spec.loader.exec_module(module)
    checks = {c.id: c for c in module.CHECKS}
    assert "prereq-field-record" in checks
    step = checks["prereq-field-record"].steps[0]
    assert step.expect_exit == 0
    assert 2 in step.skip_exit_codes and 3 in step.skip_exit_codes
