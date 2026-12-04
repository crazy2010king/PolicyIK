#!/usr/bin/env python3
"""scripts/probe_udp_dual_arm.py —— 双臂 UDP 主动上报「帧归属可分性」探针

为什么需要（M002-S00-T02）
--------------------------
厂商 SDK 把 ``rm_realtime_arm_state_call_back`` 注册在**模块级**
（见 :mod:`rm75_drake.device.realtime`），回调入参**没有源地址**
⇒ 两台臂只要向同一个 UDP 端口推送，帧归属就不明；即便端口不同，
**单进程内**用厂商 SDK 的那个回调也拿不到「这帧来自哪台臂」。

这是 S01（双臂真机共同搬运）的架构分叉点，必须先有**可判定的结论**：

* ``separable_by_port``       —— 每臂一个上报端口，且实测「端口 → 来源 IP」映射
  与配置一致 ⇒ **按端口即可归属**（用独立 socket 观察时成立）；
* ``requires_process_per_arm`` —— 两臂共用同一上报端口 ⇒ 单进程无法归属，
  必须一臂一进程（或各臂独立上报端口 + 独立 socket）；
* ``inconclusive``            —— 证据不足（零帧 / 未知来源 / 某臂静默 /
  端口与来源 IP 不自洽）⇒ **未验证**，不得当作通过。

纪律
----
* 本脚本**不下发任何运动指令**（源码里没有任何运动 API 调用路径）；
* 现场模式（``--live``）默认**只读**：只开 socket 接收，不改机械臂任何配置；
* 现场模式必须显式 ``--allow-motion``（项目统一安全闸，见 AGENTS.md §3），
  且启动前会先做**真机可达性探测**（:func:`rm75_drake.device.hardware_gate.probe_hardware`）
  与**按 arm_ip 分键的真机互斥锁**（:func:`rm75_drake.device.hardware_lock.hardware_lock`）；
* 探针**不修改** :mod:`rm75_drake.device.realtime` 的生产行为，只复用它的类。

用法
----
    # 离线：用录到的帧做分类（纯函数内核，无硬件）
    python3 scripts/probe_udp_dual_arm.py \\
        --arm left=192.168.1.18:8081 --arm right=192.168.1.19:8082 \\
        --frames frames.json

    # 离线：直接用设备配置（devices/*.yaml）当臂端点
    python3 scripts/probe_udp_dual_arm.py --config devices/rm75_b_192_168_1_18.yaml

    # 现场：只开接收（需 --allow-motion）
    python3 scripts/probe_udp_dual_arm.py --live --duration 10 --allow-motion \\
        --arm left=192.168.1.18:8081 --arm right=192.168.1.19:8082

退出码
------
0  结论已判定（separable_by_port / requires_process_per_arm）
1  **inconclusive**（证据不足 ⇒ 该项**未验证**，不是失败也不是通过）
2  参数或环境错误（缺 --allow-motion / 端点非法 / 帧文件损坏 / 真机不可达）
"""

from __future__ import annotations

import argparse
import json
import socket
import sys
import time
from contextlib import ExitStack
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Any, Dict, List, Sequence

REPO_ROOT = Path(__file__).resolve().parents[1]
if str(REPO_ROOT / "src") not in sys.path:
    sys.path.insert(0, str(REPO_ROOT / "src"))

EXIT_OK = 0
EXIT_INCONCLUSIVE = 1
EXIT_ENV = 2

CONCLUSION_SEPARABLE = "separable_by_port"
CONCLUSION_PROCESS_PER_ARM = "requires_process_per_arm"
CONCLUSION_INCONCLUSIVE = "inconclusive"


@dataclass(frozen=True)
class ArmEndpoint:
    """一条臂的上报端点。"""

    arm_id: str
    arm_ip: str
    udp_port: int


@dataclass(frozen=True)
class ObservedFrame:
    """一条被观察到的 UDP 帧（只保留归属判定需要的字段）。"""

    udp_port: int
    source_ip: str = ""


# ── 纯函数内核（离线可测）────────────────────────────────────────────────
def classify(arms: Sequence[ArmEndpoint], frames: Sequence[ObservedFrame]) -> Dict[str, Any]:
    """判定双臂 UDP 帧的**可分性**。

    参数
    ----
    arms:
        各臂的上报端点（arm_id / arm_ip / udp_port）。
    frames:
        观察到的帧序列（端口 + 来源 IP；来源 IP 可为空 ⇒ 未知）。

    返回
    ----
    dict
        含 ``conclusion`` / ``reasons`` / ``frames_observed`` / ``arms`` /
        ``port_to_source_ips`` 等字段，可直接 JSON 序列化。
    """
    reasons: List[str] = []
    arm_list = list(arms)
    frame_list = list(frames)

    # 端口 → 来源 IP 集合
    port_sources: Dict[int, List[str]] = {}
    for frame in frame_list:
        bucket = port_sources.setdefault(int(frame.udp_port), [])
        src = str(frame.source_ip or "")
        if src and src not in bucket:
            bucket.append(src)

    # 每臂收到的帧数（按端口归属）
    per_arm: List[Dict[str, Any]] = []
    frames_by_arm: Dict[str, int] = {}
    for arm in arm_list:
        count = sum(1 for f in frame_list if int(f.udp_port) == int(arm.udp_port))
        frames_by_arm[arm.arm_id] = int(count)
        per_arm.append(
            {
                **asdict(arm),
                "frames": int(count),
                "observed_source_ips": list(port_sources.get(int(arm.udp_port), [])),
            }
        )

    # ── 判定 ─────────────────────────────────────────────────────────
    # 1) 零帧 ⇒ 无任何证据
    if not frame_list:
        reasons.append("no_frames:未观察到任何 UDP 帧")
        conclusion = CONCLUSION_INCONCLUSIVE
    else:
        # 2) 两臂共用同一上报端口 ⇒ 单进程无法归属
        by_port: Dict[int, List[str]] = {}
        for arm in arm_list:
            by_port.setdefault(int(arm.udp_port), []).append(arm.arm_id)
        shared = sorted(p for p, ids in by_port.items() if len(ids) > 1)
        if shared:
            reasons.append(
                "shared_udp_port:臂 "
                + " / ".join(
                    f"{by_port[p]} 共用上报端口 {p}" for p in shared
                )
                + " ⇒ 帧不可按端口归属"
            )
            conclusion = CONCLUSION_PROCESS_PER_ARM
        else:
            known_ips = {arm.arm_ip for arm in arm_list}
            unknown = sorted(
                {
                    src
                    for srcs in port_sources.values()
                    for src in srcs
                    if src and src not in known_ips
                }
            )
            if unknown:
                reasons.append(
                    "unknown_source_ip:观察到不属于任何臂的来源 IP " + ", ".join(unknown)
                )
                conclusion = CONCLUSION_INCONCLUSIVE
            else:
                silent = [
                    arm.arm_id for arm in arm_list if frames_by_arm[arm.arm_id] == 0
                ]
                if silent:
                    reasons.append(
                        "arm_silent:臂 " + " / ".join(silent) + " 未收到任何帧"
                    )
                    conclusion = CONCLUSION_INCONCLUSIVE
                else:
                    mismatch = []
                    for arm in arm_list:
                        srcs = set(port_sources.get(int(arm.udp_port), []))
                        if srcs and srcs != {arm.arm_ip}:
                            mismatch.append(
                                f"{arm.arm_id}(端口 {arm.udp_port} 实际来源 "
                                f"{sorted(srcs)})"
                            )
                    if mismatch:
                        reasons.append(
                            "port_source_mismatch:端口与来源 IP 不自洽 —— "
                            + "; ".join(mismatch)
                        )
                        conclusion = CONCLUSION_INCONCLUSIVE
                    else:
                        reasons.append(
                            "distinct_ports_and_consistent_sources:"
                            "各臂上报端口互不相同，且端口 → 来源 IP 映射与配置一致"
                        )
                        conclusion = CONCLUSION_SEPARABLE

    return {
        "conclusion": conclusion,
        "reasons": reasons,
        "frames_observed": len(frame_list),
        "arms": per_arm,
        "port_to_source_ips": {
            str(port): list(srcs) for port, srcs in sorted(port_sources.items())
        },
        "sdk_in_process_attribution": False,
        "note": (
            "厂商 SDK 的 rm_realtime_arm_state_call_back 是**模块级**回调且入参无源地址"
            "（src/rm75_drake/device/realtime.py）⇒ 单进程内用 SDK 收帧无法按臂归属；"
            "本结论基于**独立 socket** 的端口 → 来源 IP 观测。"
        ),
        "generated_at": time.strftime("%Y-%m-%dT%H:%M:%S%z"),
    }


# ── 端点与帧的装载 ───────────────────────────────────────────────────────
def parse_arm_spec(spec: str) -> ArmEndpoint:
    """解析 ``臂名=IP:端口``。"""
    if "=" not in spec:
        raise ValueError(f"臂端点格式错误：{spec!r}（应为 臂名=IP:端口）")
    arm_id, addr = spec.split("=", 1)
    arm_id = arm_id.strip()
    addr = addr.strip()
    if ":" not in addr:
        raise ValueError(f"臂端点格式错误：{spec!r}（应为 臂名=IP:端口）")
    host, port = addr.rsplit(":", 1)
    try:
        port_int = int(port)
    except ValueError as exc:
        raise ValueError(f"臂端点端口非法：{spec!r}") from exc
    if not arm_id or not host:
        raise ValueError(f"臂端点格式错误：{spec!r}（应为 臂名=IP:端口）")
    if not 1 <= port_int <= 65535:
        raise ValueError(f"臂端点端口越界：{spec!r}")
    return ArmEndpoint(arm_id=arm_id, arm_ip=host, udp_port=port_int)


def load_arm_from_config(path: Path) -> ArmEndpoint:
    """从设备配置（devices/*.yaml）读出一个臂端点。"""
    import yaml

    data = yaml.safe_load(Path(path).read_text(encoding="utf-8")) or {}
    arm_ip = str(data.get("arm_ip") or "")
    if not arm_ip:
        raise ValueError(f"设备配置缺少 arm_ip：{path}")
    arm_id = str(data.get("name") or Path(path).stem)
    udp_port = int(data.get("udp_port") or 8080)
    return ArmEndpoint(arm_id=arm_id, arm_ip=arm_ip, udp_port=udp_port)


def load_frames(path: Path) -> List[ObservedFrame]:
    """从 JSON 文件读入观察到的帧。

    支持两种形态::

        [{"port": 8081, "source_ip": "192.168.1.18"}, ...]
        {"frames": [{"udp_port": 8081, "source_ip": "..."}]}
    """
    data = json.loads(Path(path).read_text(encoding="utf-8"))
    if isinstance(data, dict):
        data = data.get("frames") or []
    if not isinstance(data, list):
        raise ValueError(f"帧文件格式错误（应为数组或 {{frames: [...]}}）：{path}")
    frames: List[ObservedFrame] = []
    for item in data:
        if not isinstance(item, dict):
            raise ValueError(f"帧条目必须是对象：{item!r}")
        port = item.get("udp_port", item.get("port"))
        if port is None:
            raise ValueError(f"帧条目缺少端口字段：{item!r}")
        frames.append(
            ObservedFrame(
                udp_port=int(port),
                source_ip=str(item.get("source_ip") or item.get("src_ip") or ""),
            )
        )
    return frames


# ── 现场模式：只开接收 ───────────────────────────────────────────────────
def observe_live(
    arms: Sequence[ArmEndpoint], duration_s: float
) -> List[ObservedFrame]:
    """按各臂的上报端口开 socket 收帧，返回观察到的帧序列。

    只接收、不发送、不改机械臂配置。
    """
    sockets: Dict[int, socket.socket] = {}
    frames: List[ObservedFrame] = []
    try:
        for port in sorted({int(a.udp_port) for a in arms}):
            sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            sock.bind(("0.0.0.0", port))
            sock.settimeout(0.2)
            sockets[port] = sock
        deadline = time.monotonic() + float(duration_s)
        while time.monotonic() < deadline:
            for port, sock in sockets.items():
                try:
                    data, addr = sock.recvfrom(65535)
                except socket.timeout:
                    continue
                except OSError:
                    continue
                del data
                frames.append(
                    ObservedFrame(udp_port=port, source_ip=str(addr[0]))
                )
    finally:
        for sock in sockets.values():
            sock.close()
    return frames


def check_hardware_reachable(arms: Sequence[ArmEndpoint]) -> List[Dict[str, Any]]:
    """对每条臂做可达性探测（只连 TCP，不发任何指令）。"""
    from rm75_drake.device.hardware_gate import probe_hardware

    results: List[Dict[str, Any]] = []
    for arm in arms:
        probe = probe_hardware(_ProbeConfig(arm.arm_ip, 8080))
        results.append(
            {
                "arm_id": arm.arm_id,
                "arm_ip": arm.arm_ip,
                "reachable": bool(probe.reachable),
                "reason": probe.reason,
                "detail": probe.detail,
            }
        )
    return results


@dataclass(frozen=True)
class _ProbeConfig:
    """最小设备配置替身（只给可达性探测用）。"""

    arm_ip: str
    tcp_port: int


# ── CLI ──────────────────────────────────────────────────────────────────
def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(
        prog="probe_udp_dual_arm.py",
        description="双臂 UDP 主动上报帧归属可分性探针（只读，不下发运动指令）",
        formatter_class=argparse.RawDescriptionHelpFormatter,
    )
    p.add_argument(
        "--arm",
        action="append",
        default=None,
        metavar="ID=IP:PORT",
        help="臂上报端点（可重复）",
    )
    p.add_argument(
        "--config",
        action="append",
        default=None,
        help="设备配置 devices/*.yaml（可重复；从配置读 arm_ip / udp_port）",
    )
    p.add_argument("--frames", default=None, help="离线帧文件（JSON）")
    p.add_argument("--live", action="store_true", help="现场模式：开 socket 收帧")
    p.add_argument(
        "--duration", type=float, default=10.0, help="现场模式收帧时长（s，默认 10）"
    )
    p.add_argument(
        "--allow-motion",
        action="store_true",
        help="现场模式安全闸（必须显式给出；本脚本本身不下发运动指令）",
    )
    p.add_argument("--out", default=None, help="把结果 JSON 写到该路径")
    return p


def main(argv=None) -> int:
    args = build_parser().parse_args(argv)

    arms: List[ArmEndpoint] = []
    try:
        for spec in args.arm or []:
            arms.append(parse_arm_spec(spec))
        for cfg in args.config or []:
            arms.append(load_arm_from_config(Path(cfg)))
    except ValueError as exc:
        print(f"[probe_udp][ERROR] {exc}", file=sys.stderr)
        return EXIT_ENV

    if not arms:
        print(
            "[probe_udp][ERROR] 至少要给出一条臂端点（--arm 或 --config）",
            file=sys.stderr,
        )
        return EXIT_ENV
    if len({a.arm_id for a in arms}) != len(arms):
        print("[probe_udp][ERROR] 臂名不能重复", file=sys.stderr)
        return EXIT_ENV

    frames: List[ObservedFrame] = []
    if args.frames:
        try:
            frames = load_frames(Path(args.frames))
        except (OSError, ValueError, json.JSONDecodeError) as exc:
            print(f"[probe_udp][ERROR] 读取帧文件失败：{exc}", file=sys.stderr)
            return EXIT_ENV

    hardware: List[Dict[str, Any]] = []
    if args.live:
        if not args.allow_motion:
            print(
                "[probe_udp][ERROR] 现场模式必须显式给出 --allow-motion"
                "（项目统一安全闸；本脚本只接收、不下发运动指令）",
                file=sys.stderr,
            )
            return EXIT_ENV
        # 真机可达性探测（只连 TCP，不发指令）
        hardware = check_hardware_reachable(arms)
        unreachable = [h for h in hardware if not h["reachable"]]
        if unreachable:
            for item in unreachable:
                print(
                    f"[probe_udp][ERROR] 臂 {item['arm_id']}（{item['arm_ip']}）不可达："
                    f"{item['detail']}",
                    file=sys.stderr,
                )
            return EXIT_ENV
        # 按 arm_ip 分键的真机互斥锁（同一 IP+port 只允许一个进程占用）
        try:
            from rm75_drake.device.hardware_lock import hardware_lock
        except Exception as exc:  # pragma: no cover - 环境异常
            print(f"[probe_udp][ERROR] 引入真机互斥锁失败：{exc}", file=sys.stderr)
            return EXIT_ENV
        lock_stack = ExitStack()
        try:
            for arm in arms:
                lock_stack.enter_context(
                    hardware_lock(arm.arm_ip, holder="probe_udp_dual_arm")
                )
        except Exception as exc:
            lock_stack.close()
            print(f"[probe_udp][ERROR] 获取真机互斥锁失败：{exc}", file=sys.stderr)
            return EXIT_ENV
        try:
            frames = observe_live(arms, args.duration)
        finally:
            lock_stack.close()

    result = classify(arms, frames)
    result["mode"] = "live" if args.live else "offline"
    if hardware:
        result["hardware"] = hardware
    if args.live:
        result["field_status"] = "MEASURED"

    text = json.dumps(result, ensure_ascii=False, indent=2, sort_keys=False)
    print(text)
    if args.out:
        out = Path(args.out)
        out.parent.mkdir(parents=True, exist_ok=True)
        out.write_text(text + "\n", encoding="utf-8")

    if result["conclusion"] == CONCLUSION_INCONCLUSIVE:
        print(
            "[probe_udp] 结论：inconclusive（证据不足 ⇒ 该项**未验证**，不得当作通过）",
            file=sys.stderr,
        )
        return EXIT_INCONCLUSIVE
    return EXIT_OK


if __name__ == "__main__":
    sys.exit(main())
