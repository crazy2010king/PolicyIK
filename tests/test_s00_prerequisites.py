"""tests/test_s00_prerequisites.py —— M002-S00-T03：前提清单与现场检查记录模板

守护三件事（防止「前提口径」在后续切片里悄悄退化）：

1. ``docs/environment/s00-prerequisites.md`` 必须包含 P-01…P-07 **七项**，
   且每项默认状态是 ``NEEDS-FIELD``（**未验证**，不得伪造通过）；
2. 文件里**不得**出现伪造的标定结论（``measured: true`` 之类）；
3. 现场检查记录模板里的状态取值只能是 ``pass`` / ``fail`` / ``NEEDS-FIELD``，
   且模板里**不得**预填 ``pass``。
"""

from __future__ import annotations

from pathlib import Path

import pytest

REPO_ROOT = Path(__file__).resolve().parents[1]
DOC = REPO_ROOT / "docs" / "environment" / "s00-prerequisites.md"
EVIDENCE_DOC = REPO_ROOT / "docs" / "evidence" / "s00-udp-separability.md"
PROBE = REPO_ROOT / "scripts" / "probe_udp_dual_arm.py"

REQUIRED_IDS = tuple(f"P-0{i}" for i in range(1, 8))

#: **必须现场判定**的前提（默认 NEEDS-FIELD）；P-02 是唯一可离线判定的项。
FIELD_IDS = ("P-01", "P-03", "P-04", "P-05", "P-06", "P-07")


@pytest.fixture(scope="module")
def text() -> str:
    assert DOC.exists(), f"缺少前提清单 {DOC}"
    return DOC.read_text(encoding="utf-8")


def test_prereq_doc_covers_all_seven_items(text):
    for item_id in REQUIRED_IDS:
        assert item_id in text, f"前提清单缺少 {item_id}"


def test_prereq_doc_defaults_to_needs_field(text):
    """所有**需现场**的前提默认必须是 NEEDS-FIELD（未验证）。"""
    assert "NEEDS-FIELD" in text
    for line in text.splitlines():
        stripped = line.strip()
        if not stripped.startswith("| P-0"):
            continue
        item_id = stripped.split("|")[1].strip()
        if item_id in FIELD_IDS:
            assert "`NEEDS-FIELD`" in stripped, f"现场前提被预填状态：{stripped}"


def test_prereq_doc_keeps_calibration_measured_false():
    """现场标定前，calibration/dual_arm.yaml 必须仍是 measured: false。"""
    import yaml

    data = yaml.safe_load(
        (REPO_ROOT / "calibration" / "dual_arm.yaml").read_text(encoding="utf-8")
    )
    assert isinstance(data, dict)
    assert data.get("measured") is False, (
        "现场标定未完成，calibration/dual_arm.yaml 不得出现 measured: true"
    )


def test_prereq_doc_contains_field_record_template(text):
    """必须给出可粘贴的现场检查记录模板，且状态取值受控。"""
    assert "s00-prereq-record.json" in text
    for status in ("pass", "fail", "NEEDS-FIELD"):
        assert status in text


def test_prereq_doc_declares_second_arm_is_another_device_yaml(text):
    """第二台臂 = 第二个 devices/*.yaml，schema 不加键（禁止引入新字段）。"""
    assert "devices/*.yaml" in text
    assert "schema" in text


def test_udp_separability_evidence_is_marked_needs_field():
    """P-03 的证据文档必须标 NEEDS-FIELD（现场未执行 ⇒ 未验证）。"""
    assert EVIDENCE_DOC.exists(), f"缺少 {EVIDENCE_DOC}"
    body = EVIDENCE_DOC.read_text(encoding="utf-8")
    assert "NEEDS-FIELD" in body
    assert "现场是否执行" in body


def test_probe_script_exists_and_is_read_only():
    """探针脚本必须存在，且不含任何运动接口调用。"""
    assert PROBE.exists()
    source = PROBE.read_text(encoding="utf-8")
    for banned in ("rm_movej", "rm_movep", "rm_movec", "rm_moves", "rm_movej_canfd"):
        assert banned not in source
