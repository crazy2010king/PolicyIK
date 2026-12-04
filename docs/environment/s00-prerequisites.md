# S00 前提清单与现场检查记录（工位就绪）

> **范围**：里程碑 **M002-h6quxw** 切片 **S00「硬件前提与工位就绪」**。
> 本文件是 S01–S04 的**唯一前提口径**：每一项都有稳定 ID（P-01…P-07）、
> 可判定的判据、以及「当前状态」。
> **状态取值**：`pass`（已现场判定通过）/ `fail`（已现场判定不通过）/ `NEEDS-FIELD`（**未验证**，需现场补测）。
>
> ⚠️ **纪律**：本文件里所有现场项默认都是 `NEEDS-FIELD`。
> 只有**人在现场**、按 runbook 执行、留下机器可读证据后，才允许改成 `pass`；
> Agent 不得代填 `pass`（AGENTS.md §3 红线：不满足前提时只允许登记为未验证，不得伪造通过）。

---

## 0. 一句话状态

| ID | 前提 | 当前状态 | 判据（可机器判定） | 证据 |
|----|------|----------|--------------------|------|
| P-01 | 第二台 RM75-B 接入并改 IP | `NEEDS-FIELD` | 第二条设备配置存在 + 该臂 L0（TCP + 网页）通过 | `docs/evidence/s00-prereq-record.json` |
| P-02 | 离线归档可重建 | `pass`（离线判定） | `python3 tools/fetch_upstream.py` 退出码 0 且逐资产状态非 `unrebuildable` | `third_party/MANIFEST.yaml` + 命令输出 |
| P-03 | UDP 双臂帧可分性 | `NEEDS-FIELD` | `scripts/probe_udp_dual_arm.py` 现场结论 ∈ {separable_by_port, requires_process_per_arm} | `docs/evidence/s00-udp-separability.md` |
| P-04 | 远程工作站网卡稳定 | `NEEDS-FIELD` | 宿主 `enx98fc84e3177a` 无 NO-CARRIER + 连续 N 分钟可达机械臂 | `docs/evidence/s00-prereq-record.json` |
| P-05 | 围栏参数现场标定 | `NEEDS-FIELD` | `calibration/dual_arm.yaml` 的 `table_height_m` / `singularity_radius_m` 回写实测值且 `measured: true` | `calibration/dual_arm.yaml` |
| P-06 | 夹爪标定物在场 | `NEEDS-FIELD` | 测力计（0–50 N，分度 ≤ 0.1 N）+ 标定工装到位 | `docs/evidence/s00-prereq-record.json` |
| P-07 | 物理急停在手 | `NEEDS-FIELD` | 现场人员在位，急停按钮在手边（**软件急停无效**，见 §红线） | `docs/evidence/s00-prereq-record.json` |

> **P-02 是唯一可以离线判定的项**：它只依赖仓库内容与网络可达的上游 `rm_models`，
> 已在 2026-12-04 实测通过（`rm_models` = upstream、`two_finger_gripper` = vendored 回退）。
> 其余 6 项都**必须有人在场**。

---

## P-01 第二台机械臂接入（改 IP）

* **需要什么**：第二台 RM75-B 上电 → 用厂商示教器把它的 IP 从默认 `192.168.1.18`
  改成一个**未占用**的地址（例如 `192.168.1.19`）→ 记录控制器代次与固件版本。
* **配置形态**：**第二个 `devices/*.yaml` 文件**（例如 `devices/rm75_b_192_168_1_19.yaml`），
  **不加任何新键**——设备配置 schema v1 不变（`arm_ip` / `tcp_port` / `udp_port` / 标定阈值…）。
  第二台臂与第一台臂**共用同一套 schema**，不引入 `arm_id` 之类的额外字段。
* **判据**：该臂跑通 L0（TCP 指令通道 + 厂商网页可达）⇒ 记入现场记录。
* **红线**：**不得**在实测前创建带伪造 IP / 伪造标定的设备配置（那会让「未验证」变成「假通过」）。

## P-02 离线归档可重建

* **判据**：

  ```bash
  python3 tools/fetch_upstream.py            # 退出码 0
  python3 tools/fetch_upstream.py --verify   # 退出码 0
  ```

  逐资产状态行必须是 `upstream` 或 `vendored`，**不得**出现 `unrebuildable`。
* **现状（2026-12-04 实测）**：`rm_models` = `upstream`；`two_finger_gripper` 的上游仓库
  已 404（Repository not found）⇒ 走 **vendored 回退**（其归档按 OpenAtom OHL 1.0 允许再分发，
  已随仓库入库并由 `versions.lock` 的 sha256 钉死）。
  `rm_models` 归档（官方网格，许可未明示）**不入库**，必须联网重建 ⇒ 断网时它就是 `unrebuildable`。
* **证据**：`third_party/MANIFEST.yaml`（含 `source` 字段）+ 工具输出。

## P-03 UDP 双臂帧可分性

* **为什么是前提**：厂商 SDK 的 `rm_realtime_arm_state_call_back` 是**模块级**回调、
  入参**无源地址** ⇒ 单进程内无法按臂归属帧。这是 S01 的架构分叉点。
* **判据**：`scripts/probe_udp_dual_arm.py`（只读，不下发运动指令）现场跑一次，
  结论 ∈ {`separable_by_port`, `requires_process_per_arm`}；
  `inconclusive` = **未验证**（证据不足），必须补测。
* **证据**：`docs/evidence/s00-udp-separability.md`（当前状态：**NEEDS-FIELD**）。

## P-04 远程工作站网卡稳定

* **背景**：宿主 `enx98fc84e3177a`（USB 网卡，`192.168.1.198/24`）曾出现 NO-CARRIER（物理掉线），
  容器虽是 host 网络，但**机械臂的可达性取决于宿主这张网卡**。
* **判据**：网卡无 NO-CARRIER + 连续观测窗口内机械臂 TCP/网页可达（建议 ≥ 30 min，
  与 30 min 长稳窗口同量级），异常次数 = 0。
* **自查**（在宿主上执行）：

  ```bash
  ip -brief link show enx98fc84e3177a     # 期望 state UP，无 NO-CARRIER
  ping -c 60 192.168.1.18                 # 期望 0% 丢包
  ```

## P-05 围栏参数现场标定

* **现状**：`calibration/dual_arm.yaml` 仍是占位值（`table_height_m: 0.75`、
  `singularity_radius_m: 0.15`）且 `measured: false`。
  上一轮实测 **TCP 高度余量仅 ~4 mm** ⇒ 围栏参数必须现场标定后才允许大范围运动。
* **判据**：两个参数都回写**实测值**，并把 `measured` 改成 `true`（附实测日期与操作者）。
* **红线**：标定前**不要**做大范围运动（见 AGENTS.md §3 红线 6）。

## P-06 夹爪标定物在场

* **需要什么**：`calibration/gripper_force.yaml` 已写明标定方法与所需设备——
  测力计 **0–50 N / 分度 ≤ 0.1 N** + 标定工装。
* **判据**：两件到位并在现场记录里登记（谁、何时、在哪）。
* **影响**：u→N 力曲线标定与「力阈值夹取闭环」（S04）没有它就**做不了**。

## P-07 物理急停在手

* **背景**：本机**软件急停无效**（`rm_set_arm_emergency_stop` 返回 `-4`）⇒ 只有物理急停算数。
* **判据**：现场有人在位，物理急停按钮在手边；急停响应时间实测 < 100 ms 属 S03 的验收项。
* **红线**：任何会动真机的操作前必须先确认这一项为 `pass`。

---

## 现场检查记录（模板）

现场执行后把下面这段 JSON 写到 `docs/evidence/s00-prereq-record.json`
（仓库内已带一份**全项 NEEDS-FIELD** 的模板）：

```json
{
  "recorded_at": "2026-12-04T18:00:00+0800",
  "operator": "<填写>",
  "site": "<工作站 / 现场位置>",
  "items": [
    {"id": "P-01", "status": "NEEDS-FIELD", "evidence": "", "note": ""},
    {"id": "P-02", "status": "NEEDS-FIELD", "evidence": "", "note": ""},
    {"id": "P-03", "status": "NEEDS-FIELD", "evidence": "", "note": ""},
    {"id": "P-04", "status": "NEEDS-FIELD", "evidence": "", "note": ""},
    {"id": "P-05", "status": "NEEDS-FIELD", "evidence": "", "note": ""},
    {"id": "P-06", "status": "NEEDS-FIELD", "evidence": "", "note": ""},
    {"id": "P-07", "status": "NEEDS-FIELD", "evidence": "", "note": ""}
  ]
}
```

* `status` 只能是 `pass` / `fail` / `NEEDS-FIELD` 三者之一。
* `evidence` 填机器可读证据路径（运行日志 JSON、截图路径、抓包统计…）；
  **状态为 `pass` 时 `evidence` 不得为空**（空口通过 = 违规）。
* 记录里**不允许**出现未经现场判定的 `pass`。

### 机器判定（结构化门禁）

```bash
python3 tools/check_prereq_record.py --json
```

| 退出码 | 含义 |
|--------|------|
| 0 | 全部 `pass` ⇒ 前提就绪 |
| 1 | 记录**格式违规**（缺项 / 状态非法 / `pass` 无证据）——真失败 |
| 2 | 记录**缺失**（还没登记）——环境未就绪 |
| 3 | 存在 `fail` / `NEEDS-FIELD` ⇒ **前提未就绪**，下游 S01–S04 不得开工 |

该工具已被 `scripts/collect_evidence.py` 的 `prereq-field-record` 检查接入
（退出码 2 / 3 记为 **SKIP**，不是 FAIL、也不是 PASS）。

---

## 与其它文档的关系

| 文档 | 职责 |
|------|------|
| `docs/environment/rm75-b-real-hardware.md` | 硬件卡（身份 / 接入参数 / 实测事实 / 红线 / 工具入口） |
| `docs/validation/RM75-B_真机验证阶梯.md` | L0–L14 阶梯判据与执行顺序 |
| `runbooks/s03_rm_device_bringup.md` | 真机接入与恢复步骤（现场按它执行） |
| 本文件 | S00 的**前提 ID 口径**（P-01…P-07）与状态登记 |
