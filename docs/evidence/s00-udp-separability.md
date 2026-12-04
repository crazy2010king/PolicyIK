# S00 证据：UDP 双臂帧归属可分性（P-03）

> **状态：NEEDS-FIELD（未验证）**
> 本文件登记 P-03 的判据与**当前状态**。现场未执行 ⇒ 不得写成「已分离」或「已通过」。

## 1. 为什么需要这条证据

厂商 SDK 把 `rm_set_realtime_arm_state_call_back` 注册在**模块级**
（`src/rm75_drake/device/realtime.py`），回调入参**没有源地址**：

* 两台臂向**同一个** UDP 端口推送 ⇒ 帧归属完全不明；
* 两台臂向**不同**端口推送 ⇒ 用独立 socket 观察时可按端口归属，
  但**单进程内用厂商 SDK 的那个回调仍然分不出来**（回调只有一个）。

⇒ S01（双臂真机共同搬运）的进程模型必须先有结论：
「一臂一进程」还是「一臂一上报端口 + 独立 socket 观察」。

## 2. 判据

```bash
# 离线：拿录到的帧跑分类内核（无需硬件）
python3 scripts/probe_udp_dual_arm.py \
    --arm left=192.168.1.18:8081 --arm right=192.168.1.19:8082 \
    --frames frames.json

# 现场：只开接收（需 --allow-motion 安全闸；脚本不下发任何运动指令）
python3 scripts/probe_udp_dual_arm.py --live --duration 30 --allow-motion \
    --arm left=192.168.1.18:8081 --arm right=192.168.1.19:8082 \
    --out docs/evidence/s00-udp-separability.json
```

结论取值：

| 结论 | 含义 | 对 S01 的约束 |
|------|------|----------------|
| `separable_by_port` | 各臂上报端口互不相同，且「端口 → 来源 IP」与配置自洽 | 可用「独立 socket 观察」；**若仍用厂商 SDK 的模块级回调，单进程内仍不可分** |
| `requires_process_per_arm` | 两臂共用同一上报端口 | 必须一臂一进程 |
| `inconclusive` | 证据不足（零帧 / 未知来源 / 某臂静默 / 端口与来源不自洽） | **未验证**，必须补测 |

退出码：`0` = 已判定；`1` = `inconclusive`（**未验证**）；`2` = 参数/环境错误。

## 3. 当前结果

| 项 | 值 |
|----|-----|
| 现场是否执行 | **否** |
| 结论 | **NEEDS-FIELD** |
| 证据文件 | （待现场补）`docs/evidence/s00-udp-separability.json` |
| 现场前提 | P-01（第二台臂接入）未完成 ⇒ 本项**必然**无法现场执行 |

> 离线部分**已验证**：分类内核的三种结论分支与 `inconclusive` 分支都有单测覆盖
> （`tests/test_udp_dual_arm_probe.py`，19 例全绿）。

## 4. 复算命令

```bash
python3 -m pytest tests/test_udp_dual_arm_probe.py -q
```
