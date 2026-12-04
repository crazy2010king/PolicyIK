"""tests/test_udp_dual_arm_probe.py —— M002-S00-T02：双臂 UDP 帧归属可分性探针

覆盖（正例）
  - 各臂上报端口互不相同 + 端口→来源 IP 自洽 ⇒ separable_by_port
  - 两臂共用同一上报端口 ⇒ requires_process_per_arm（单进程无法归属）
  - 设备配置（devices/*.yaml）可当臂端点读入
  - CLI：``--help`` 可运行；离线分类输出 JSON 且退出码符合契约

覆盖（负例）
  - 零帧 ⇒ inconclusive（**未验证**，不得当作通过）
  - 未知来源 IP / 某臂静默 / 端口与来源 IP 不自洽 ⇒ inconclusive
  - 现场模式缺 ``--allow-motion`` ⇒ 拒绝执行（安全闸）
  - 臂端点写法非法 ⇒ 退出码 2
"""

from __future__ import annotations

import importlib.util
import json
import subprocess
import sys
from pathlib import Path

import pytest

REPO_ROOT = Path(__file__).resolve().parents[1]
SCRIPT = REPO_ROOT / "scripts" / "probe_udp_dual_arm.py"


def _load_module():
    name = "probe_udp_dual_arm"
    spec = importlib.util.spec_from_file_location(name, SCRIPT)
    module = importlib.util.module_from_spec(spec)
    # dataclass + `from __future__ import annotations` 需要模块已登记在 sys.modules
    sys.modules[name] = module
    spec.loader.exec_module(module)
    return module


@pytest.fixture(scope="module")
def probe():
    return _load_module()


def run_script(*args, timeout: int = 120):
    return subprocess.run(
        [sys.executable, str(SCRIPT), *args],
        cwd=str(REPO_ROOT),
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=True,
        timeout=timeout,
    )


# ── 纯函数内核 ───────────────────────────────────────────────────────────
def test_distinct_ports_with_consistent_sources_is_separable(probe):
    arms = [
        probe.ArmEndpoint("left", "192.168.1.18", 8081),
        probe.ArmEndpoint("right", "192.168.1.19", 8082),
    ]
    frames = [
        probe.ObservedFrame(8081, "192.168.1.18"),
        probe.ObservedFrame(8082, "192.168.1.19"),
        probe.ObservedFrame(8081, "192.168.1.18"),
    ]
    result = probe.classify(arms, frames)
    assert result["conclusion"] == "separable_by_port"
    assert result["frames_observed"] == 3
    assert {a["arm_id"]: a["frames"] for a in result["arms"]} == {"left": 2, "right": 1}
    assert result["sdk_in_process_attribution"] is False


def test_shared_port_requires_process_per_arm(probe):
    """两臂共用同一端口 ⇒ 帧不可按端口归属 ⇒ 必须一臂一进程。"""
    arms = [
        probe.ArmEndpoint("left", "192.168.1.18", 8080),
        probe.ArmEndpoint("right", "192.168.1.19", 8080),
    ]
    frames = [
        probe.ObservedFrame(8080, "192.168.1.18"),
        probe.ObservedFrame(8080, "192.168.1.19"),
    ]
    result = probe.classify(arms, frames)
    assert result["conclusion"] == "requires_process_per_arm"
    assert any("shared_udp_port" in r for r in result["reasons"])


def test_zero_frames_is_inconclusive(probe):
    arms = [
        probe.ArmEndpoint("left", "192.168.1.18", 8081),
        probe.ArmEndpoint("right", "192.168.1.19", 8082),
    ]
    result = probe.classify(arms, [])
    assert result["conclusion"] == "inconclusive"
    assert result["frames_observed"] == 0
    assert any("no_frames" in r for r in result["reasons"])


def test_unknown_source_ip_is_inconclusive(probe):
    arms = [
        probe.ArmEndpoint("left", "192.168.1.18", 8081),
        probe.ArmEndpoint("right", "192.168.1.19", 8082),
    ]
    frames = [
        probe.ObservedFrame(8081, "192.168.1.18"),
        probe.ObservedFrame(8082, "10.0.0.9"),
    ]
    result = probe.classify(arms, frames)
    assert result["conclusion"] == "inconclusive"
    assert any("unknown_source_ip" in r for r in result["reasons"])


def test_silent_arm_is_inconclusive(probe):
    """某臂一帧未收 ⇒ 不能宣称「已分离」（否则是假绿灯）。"""
    arms = [
        probe.ArmEndpoint("left", "192.168.1.18", 8081),
        probe.ArmEndpoint("right", "192.168.1.19", 8082),
    ]
    frames = [probe.ObservedFrame(8081, "192.168.1.18")]
    result = probe.classify(arms, frames)
    assert result["conclusion"] == "inconclusive"
    assert any("arm_silent" in r for r in result["reasons"])


def test_port_source_mismatch_is_inconclusive(probe):
    """端口与来源 IP 不自洽 ⇒ 端口不能当归属依据。"""
    arms = [
        probe.ArmEndpoint("left", "192.168.1.18", 8081),
        probe.ArmEndpoint("right", "192.168.1.19", 8082),
    ]
    frames = [
        probe.ObservedFrame(8081, "192.168.1.19"),
        probe.ObservedFrame(8082, "192.168.1.18"),
    ]
    result = probe.classify(arms, frames)
    assert result["conclusion"] == "inconclusive"
    assert any("port_source_mismatch" in r for r in result["reasons"])


# ── 端点解析 ─────────────────────────────────────────────────────────────
def test_parse_arm_spec(probe):
    arm = probe.parse_arm_spec("left=192.168.1.18:8081")
    assert arm.arm_id == "left"
    assert arm.arm_ip == "192.168.1.18"
    assert arm.udp_port == 8081


@pytest.mark.parametrize("spec", ["left", "left=192.168.1.18", "left=192.168.1.18:abc", "=1.2.3.4:80"])
def test_parse_arm_spec_rejects_bad_input(probe, spec):
    with pytest.raises(ValueError):
        probe.parse_arm_spec(spec)


def test_load_arm_from_device_config(probe):
    arm = probe.load_arm_from_config(REPO_ROOT / "devices" / "rm75_b_192_168_1_18.yaml")
    assert arm.arm_ip == "192.168.1.18"
    assert arm.udp_port == 8080
    assert arm.arm_id == "rm75_b_192_168_1_18"


# ── CLI 契约 ─────────────────────────────────────────────────────────────
def test_script_help_runs():
    proc = run_script("--help")
    assert proc.returncode == 0
    assert "--allow-motion" in proc.stdout
    assert "--frames" in proc.stdout


def test_cli_offline_classification(tmp_path):
    frames_file = tmp_path / "frames.json"
    frames_file.write_text(
        json.dumps(
            [
                {"port": 8081, "source_ip": "192.168.1.18"},
                {"port": 8082, "source_ip": "192.168.1.19"},
            ]
        ),
        encoding="utf-8",
    )
    proc = run_script(
        "--arm", "left=192.168.1.18:8081",
        "--arm", "right=192.168.1.19:8082",
        "--frames", str(frames_file),
    )
    assert proc.returncode == 0, proc.stderr
    payload = json.loads(proc.stdout)
    assert payload["conclusion"] == "separable_by_port"
    assert payload["mode"] == "offline"


def test_cli_inconclusive_exit_code(tmp_path):
    frames_file = tmp_path / "frames.json"
    frames_file.write_text("[]", encoding="utf-8")
    proc = run_script(
        "--arm", "left=192.168.1.18:8081",
        "--frames", str(frames_file),
    )
    assert proc.returncode == 1, "证据不足 ⇒ 退出码 1（未验证），不得当通过"
    payload = json.loads(proc.stdout)
    assert payload["conclusion"] == "inconclusive"


def test_cli_live_requires_allow_motion():
    proc = run_script("--live", "--arm", "left=192.168.1.18:8081")
    assert proc.returncode == 2
    assert "--allow-motion" in proc.stderr


def test_cli_rejects_missing_arms():
    proc = run_script()
    assert proc.returncode == 2
    assert "臂端点" in proc.stderr


def test_cli_rejects_bad_arm_spec():
    proc = run_script("--arm", "left")
    assert proc.returncode == 2


# ── 红线：探针不得下发运动指令 ───────────────────────────────────────────
def test_probe_source_has_no_motion_api():
    """探针源码里不得出现任何厂商运动/轨迹下发接口。"""
    source = SCRIPT.read_text(encoding="utf-8")
    for banned in (
        "rm_movej",
        "rm_movep",
        "rm_movec",
        "rm_moves",
        "rm_movej_follow",
        "rm_movej_canfd",
    ):
        assert banned not in source, f"探针不得调用运动接口：{banned}"
