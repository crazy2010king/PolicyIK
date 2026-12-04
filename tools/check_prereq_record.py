#!/usr/bin/env python3
"""tools/check_prereq_record.py —— 现场前提登记记录的**结构化门禁**（M002-S00）

为什么需要
----------
``docs/environment/s00-prerequisites.md`` 定义了 S00 的前提 ID（P-01…P-07）与
状态口径（``pass`` / ``fail`` / ``NEEDS-FIELD``）。但文档本身**不可判定** ⇒
「前提不满足 ⇒ 下游（S01–S04）应被 blocked」只能靠人读。

本工具把现场登记记录（``docs/evidence/s00-prereq-record.json``）变成**机器可读状态**：

* 记录缺失 ⇒ 退出码 **2**（环境未就绪：还没登记）；
* 记录**格式违规**（缺项 / 状态取值非法 / ``pass`` 却没有证据路径）⇒ 退出码 **1**
  （真失败：登记本身不合格）；
* 存在 ``fail`` / ``NEEDS-FIELD`` 项 ⇒ 退出码 **3**（未就绪 ⇒ 下游不得开工）；
* 全部 ``pass`` ⇒ 退出码 **0**。

退出码 3 与 2 都被 ``scripts/collect_evidence.py`` 的 ``prereq-field-record``
检查记为 **SKIP**（不是失败、也不是通过）。

用法
----
    python3 tools/check_prereq_record.py
    python3 tools/check_prereq_record.py --json
"""

from __future__ import annotations

import argparse
import json
import re
import sys
from pathlib import Path
from typing import Any, Dict, List

REPO_ROOT = Path(__file__).resolve().parents[1]

DEFAULT_RECORD = REPO_ROOT / "docs" / "evidence" / "s00-prereq-record.json"
DEFAULT_CHECKLIST = REPO_ROOT / "docs" / "environment" / "s00-prerequisites.md"

#: 允许的状态取值（与前提清单文档同一口径）。
ALLOWED_STATUS = ("pass", "fail", "NEEDS-FIELD")

EXIT_OK = 0
EXIT_FAIL = 1
EXIT_ENV = 2
EXIT_NOT_READY = 3

#: 前提 ID 的字面量形态（P-01 … P-07）。
PREREQ_ID_RE = re.compile(r"P-\d{2}")


def checklist_ids(path: Path) -> List[str]:
    """从前提清单文档里抽出前提 ID（唯一真相源 = 那份文档）。"""
    text = Path(path).read_text(encoding="utf-8")
    found: List[str] = []
    for match in PREREQ_ID_RE.findall(text):
        if match not in found:
            found.append(match)
    return sorted(found)


def validate(record: Any, required_ids: List[str]) -> List[str]:
    """校验记录结构，返回问题列表（空列表 = 合格）。"""
    problems: List[str] = []
    if not isinstance(record, dict):
        return ["记录根节点必须是对象"]
    items = record.get("items")
    if not isinstance(items, list):
        return ["记录缺少 items 数组"]
    seen: List[str] = []
    for index, item in enumerate(items):
        if not isinstance(item, dict):
            problems.append(f"items[{index}] 必须是对象")
            continue
        item_id = str(item.get("id") or "")
        if not item_id:
            problems.append(f"items[{index}] 缺少 id")
            continue
        if item_id in seen:
            problems.append(f"{item_id} 重复出现")
        seen.append(item_id)
        status = str(item.get("status") or "")
        if status not in ALLOWED_STATUS:
            problems.append(
                f"{item_id}: 状态取值非法 {status!r}（允许 {', '.join(ALLOWED_STATUS)}）"
            )
        evidence = str(item.get("evidence") or "").strip()
        if status == "pass" and not evidence:
            problems.append(f"{item_id}: 状态为 pass 却没有证据路径（不得空口通过）")
    missing = [item_id for item_id in required_ids if item_id not in seen]
    if missing:
        problems.append("记录缺少前提项：" + ", ".join(missing))
    unknown = [item_id for item_id in seen if item_id not in required_ids]
    if unknown:
        problems.append("记录含未知前提项：" + ", ".join(unknown))
    return problems


def summarize(record: Dict[str, Any], required_ids: List[str]) -> Dict[str, Any]:
    """按前提 ID 汇总状态（缺项按 NEEDS-FIELD 计）。"""
    by_id: Dict[str, str] = {}
    evidence: Dict[str, str] = {}
    for item in record.get("items") or []:
        if not isinstance(item, dict):
            continue
        item_id = str(item.get("id") or "")
        by_id[item_id] = str(item.get("status") or "NEEDS-FIELD")
        evidence[item_id] = str(item.get("evidence") or "")
    rows = []
    for item_id in required_ids:
        rows.append(
            {
                "id": item_id,
                "status": by_id.get(item_id, "NEEDS-FIELD"),
                "evidence": evidence.get(item_id, ""),
            }
        )
    passed = [row["id"] for row in rows if row["status"] == "pass"]
    unmet = [row["id"] for row in rows if row["status"] != "pass"]
    return {
        "items": rows,
        "passed": passed,
        "unmet": unmet,
        "ready": not unmet,
        "operator": str(record.get("operator") or ""),
        "recorded_at": str(record.get("recorded_at") or ""),
        "site": str(record.get("site") or ""),
    }


def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(
        prog="check_prereq_record.py",
        description="现场前提登记记录的结构化门禁（P-01…P-07）",
    )
    p.add_argument("--record", default=str(DEFAULT_RECORD), help="现场登记记录 JSON")
    p.add_argument(
        "--checklist", default=str(DEFAULT_CHECKLIST), help="前提清单文档（前提 ID 的唯一真相源）"
    )
    p.add_argument("--json", action="store_true", help="输出机器可读结果")
    return p


def main(argv=None) -> int:
    args = build_parser().parse_args(argv)
    record_path = Path(args.record)
    checklist_path = Path(args.checklist)

    if not checklist_path.exists():
        print(
            f"[prereq][ERROR] 前提清单缺失：{checklist_path}",
            file=sys.stderr,
        )
        return EXIT_FAIL
    required_ids = checklist_ids(checklist_path)
    if not required_ids:
        print(
            f"[prereq][ERROR] 前提清单里没解析出任何前提 ID：{checklist_path}",
            file=sys.stderr,
        )
        return EXIT_FAIL

    if not record_path.exists():
        print(
            f"[prereq][SKIP] 现场前提登记记录缺失：{record_path}\n"
            "  尚未登记 ⇒ 前提未就绪（下游 S01–S04 不得开工）。",
            file=sys.stderr,
        )
        return EXIT_ENV

    try:
        record = json.loads(record_path.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError) as exc:
        print(f"[prereq][ERROR] 登记记录无法解析：{exc}", file=sys.stderr)
        return EXIT_FAIL

    problems = validate(record, required_ids)
    if problems:
        for problem in problems:
            print(f"[prereq][ERROR] {problem}", file=sys.stderr)
        return EXIT_FAIL

    summary = summarize(record, required_ids)
    if args.json:
        print(json.dumps(summary, ensure_ascii=False, indent=2))
    else:
        for row in summary["items"]:
            print(f"  {row['id']}: {row['status']}")
        print(
            f"[prereq] 已登记 {len(summary['passed'])}/{len(required_ids)} 项"
            f"（登记人 {summary['operator'] or '未填'}，时间 {summary['recorded_at'] or '未填'}）"
        )

    if summary["ready"]:
        return EXIT_OK
    print(
        "[prereq] 前提未就绪：" + ", ".join(summary["unmet"]) + "（**未验证**项不得当作通过）",
        file=sys.stderr,
    )
    return EXIT_NOT_READY


if __name__ == "__main__":
    sys.exit(main())
