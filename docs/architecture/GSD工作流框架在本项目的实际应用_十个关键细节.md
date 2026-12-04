# GSD 工作流框架在本项目的实际应用：10 个关键细节与它们的最大作用

> **范围**：里程碑 **M001-acm1jg**（已关闭）+ **M002-h6quxw**（进行中），切片 15 个、任务 72 个。
> **口径**：所有数字来自仓库内可复算的产物（`.gsd/` 台账、`versions.lock`、`docs/evidence/`、
> CI 输出），不引用任何"听说"。
> **一句话结论**：GSD 在本项目里真正做的**不是**"管理任务"，而是
> **把"完成"的判定权从模型手里拿走，交给可复算的命令 + 可追责的台账**。

---

## 1. 三层真相源分工（过程 / 技术 / 证据）

| 层 | 载体 | 性质 | 本项目落点 |
|----|------|------|-----------|
| 过程 | `.gsd/`（STATE/QUEUE/DECISIONS/KNOWLEDGE/REQUIREMENTS + `gsd.db`） | **本地过程记录，gitignore** | 决策 D001–D049、知识 L001–L061、需求 19 条 |
| 技术 | `versions.lock` / `licenses/registry.yaml` / `src/` | **唯一真相源，入 git** | 17 个钉版包、13 条禁用接口、19 条白名单、2 个上游资产 |
| 证据 | `docs/evidence/` | **机器可读 JSON + 人类可读 Markdown 双份，入 git** | 19 份证据文件 + 索引 README |

* **作用机制**：D046 明确"证据入 git 位置 = `docs/evidence/`，`.gsd/` 不作证据载体"。
  这一句把"可复算的结论"与"过程的临时状态"**物理隔离**——
  第三方 clone 仓库就能复算全部结论，而 GSD 本地库损坏/迁移不会污染交付物。
* **若无**：任何"我说做完了"都只能靠信任；出问题时无法区分"没做"与"做了但没记"。

## 2. 切片 = 可独立验证的契约

* **落点**：M001 10 片 + M002 5 片；每片带 `goal / success_criteria / proof_level /
  integration_closure / observability_impact` 五个字段。
* **作用机制**：切片把"做完"从主观判断改成**可判定谓词**。
  M002-S00 的 `success_criteria` 直接决定了 `docs/environment/s00-prerequisites.md`
  的 P-01…P-07 七项清单与状态取值（`pass` / `fail` / `NEEDS-FIELD`）。
* **若无**：里程碑会退化成"一堆任务做完 = 里程碑完成"，现场未验证的项会被顺手写成通过。

## 3. 任务 = 带 `verify` 命令的原子单元

* **落点**：72 个任务，每个带 `description / files / verify / expected_output`。
  例：S00-T01 的 verify 就是 `pytest tests/test_fetch_upstream.py tests/test_mesh_tools.py -q`。
* **作用机制**：任务完成的判据是**命令退出码**，不是 agent 的自述。
  本轮 S00 四项任务因此可以由两个不同执行者（GSD 执行器 / lead bot）产出同一份可验证结果。
* **若无**："完成"变成叙述性判断，回归时无法机械复跑。

## 4. 决策台账：D001–D049，每条带 Why / 决定 / 后果

* **落点**：D045 把 `tools/verify_env.py` 的退出码语义钉死为 `0=通过 / 1=检查失败 / 2=参数或环境错误`，
  并把"参数错误"校验**前置到任何子检查与任何 Drake 导入之前**；D047 接受官方 URDF 的
  2.2407e-6 m 固有残差并把 FK 门槛放宽到 <5e-6 m。
* **作用机制**：记录"**为什么不那样做**"，让后来者不会重复讨论、也不会悄悄回退口径。
  D047 尤其典型：它把"我们的模型不如官方 URDF 精确"从缺陷变成**已接受的模型来源事实**。
* **若无**：口径漂移（S09 的 5 条 roadmap 评估里 5 条都是口径漂移问题）。

## 5. 知识台账 L001–L061：只记"非显然的坑"

* **落点**：L055（官方 URDF rpy=1.5708 ⇒ FK 固有残差 2.2407e-6 m）、
  L056（本机无整数版 GCS 求解器 ⇒ 一切 GCS 数字都是凸松弛口径）、
  L059（`gsd headless next` 每 unit 会 `signal-exit` ⇒ 执行中的 worktree 改动被回收）、
  L060（`.gsd/gsd.db` 层级状态只能由 Domain Operation 变更）。
* **作用机制**：把一次性踩坑变成**跨会话可检索**的护栏；其中 L055/L056 已被测试固化，
  L059/L060 是本轮现场学到的运行时约束。
* **若无**：同一个坑每季度重踩一次；"本机 GCS 是凸松弛"这类口径会被写成"达标"。

## 6. 需求 → Proof 闭环（19 条需求，3 条 validated）

* **落点**：`.gsd/REQUIREMENTS.md`（R001–R019）+ `docs/evidence/REQUIREMENTS-PROOF.md`
  + 守护用例 `tests/test_evidence_docs.py`（索引必须覆盖 `docs/evidence/` 下**全部** md；
  旧占位字面量 `unmapped` 出现即判红）。
* **作用机制**：需求、实现、证据三者**强制对齐**；"实现了但口径没对齐"会被守护用例挡住。
* **若无**：证据库会悄悄变成"曾经跑过的命令历史"，而不是"当前口径的证明"。

## 7. 唯一证据收集器：声明式清单 + 严格区分 FAIL / SKIP

* **落点**：`scripts/collect_evidence.py`，现 12 个检查项
  （`unit / env / static / cli / plan / fault / ci` + **新增 `prereq`**），
  每项写明命令 / 期望退出码 / 判定正则 / 超时；输出机器可读 JSON。
* **作用机制**：`SKIP` 与 `PASS` **分开计数**——环境未就绪不会被伪装成通过，
  真实失败不会被降级成跳过。例：归档实体未物化 ⇒ 退出码 2 ⇒ 记 **SKIP**；
  sha256 不一致 ⇒ 退出码 1 ⇒ 记 **FAIL**。
* **若无**："未验证"会在一次次复跑中被渲染成"通过"，这是机器人项目最危险的静默失败。

## 8. 证据面（docs/evidence/）与台账面（.gsd/）的**双份**约定

* **落点**：`docs/evidence/README.md` 索引逐条列出覆盖需求 / 内容摘要 / **可粘贴的复算命令**；
  本轮新增的 `s00-udp-separability.md`、`s00-prereq-record.json` 均已入索引。
* **作用机制**：每条证据都自带"怎么复算"，索引本身就是一张**可执行验收入口**。
* **若无**：证据只能"相信"，无法在别的机器上重放。

## 9. 数据库权限模型：层级状态只能由 Domain Operation 变更

* **落点**：`.gsd/gsd.db` 的触发器 `trg_milestones/slices/tasks_status_authority`：
  直接 `UPDATE tasks SET status=...` 会得到
  `the status of a hierarchy row changes only in a Domain Operation`（本轮 L060 实测）。
* **作用机制**：**台账不可手改** ⇒ 审计可信、状态与执行记录（attempt / recovery / lifecycle）自洽。
  反过来说，这也决定了"想跳过流程直接改状态"是做不到的。
* **若无**：数据库变成"谁想改就改"的记事本，里程碑完成记录失去证据价值。

## 10. 工作区隔离 + 失败恢复语义

* **落点**：`~/.gsd/PREFERENCES.md` 的 `git.isolation: worktree` +
  `main_branch: feat-drake` + `merge_strategy: merge`（保留真实合并提交）；
  运行时侧 `dispatch → attempt → recovery` 生命周期，失败进 `task-recovery-*`，
  需带修复证据才允许重进（fence 机制）。
* **作用机制**：长任务不污染主线，合并历史可读（"哪个里程碑从哪条分支并过来"）；
  失败**不会**静默变成通过——本轮 T01 的中途改动被 abort 回收（L059），
  促使流程改为"由 lead bot 直接实现 + 自验 + 过程记入 `02-00-SUMMARY.md`"。
* **若无**：中途失败会留下"半成品 + 绿勾"的假象。

---

## 11. 作用机制总图：10 个细节如何咬合成一条链

```
切片契约(S00 SC)  ──►  任务 verify 命令  ──►  证据收集器(FAIL/SKIP 分离)
      │                      │                        │
      │                      ▼                        ▼
      └──► 前提清单 P-01…P-07  ──►  决策/知识台账  ──►  可复算 JSON + Markdown
                 │                      （口径不回退）        （入 git，可交接）
                 ▼
         现场登记记录（pass/fail/NEEDS-FIELD）──► 结构化门禁（退出码 0/1/2/3）
```

**最大杠杆点排序（按"一旦失效会污染多少下游结论"）**：

1. **唯一真相源 + 证据入 git**（§1、§8）——失效即整条链的可信度归零；
2. **FAIL / SKIP 严格分离**（§7）——失效即产生"假通过"，机器人项目最致命；
3. **切片契约 + 任务 verify**（§2、§3）——失效即"完成"退回主观；
4. **决策/知识台账**（§4、§5）——失效即口径漂移（历史已发生 5 次）；
5. **权限模型 + 恢复语义**（§9、§10）——失效即审计与失败处置失真。

## 12. 本轮（S00）里被框架逼出来的三个"诚实化"改造

| 框架约束 | 逼出的改造 | 结果 |
|---|---|---|
| 任务必须有 `verify` 命令 | T01 的修复必须能写成两条 pytest | 镜像回退/404 回退/unrebuildable/路径同源四类分支各有断言 |
| 现场项不得写成"已完成" | 前提必须**机器可判** | `tools/check_prereq_record.py`（0/1/2/3）+ `prereq-field-record` 检查（2/3 ⇒ SKIP） |
| 证据必须入 git 且可复算 | 归档链要能在断网/404 下重建 | `two_finger_gripper` 元数据归档 vendored 入库；`rm_models` 断网即 `unrebuildable`（非零退出） |

> **一句话**：GSD 的价值不在"帮我少写代码"，而在**逼我把"我觉得做完了"翻译成
> "别人可以复算的结论"**——这正是机器人项目里唯一能防住"假通过"的东西。
