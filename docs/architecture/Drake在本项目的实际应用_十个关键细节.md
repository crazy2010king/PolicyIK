# Drake 在本项目的实际应用：十个关键细节与它们的最大作用

> **里程碑**：M001-acm1jg（已关闭）· M002-h6quxw（进行中）
> **定位**：本仓自研 38 831 行、49 个文件 import pydrake 的规划/任务栈，底层几何与运动学
> **全部**由 Drake 承担；设备层（8 589 行）**零 pydrake**——Drake 不碰真机。
> **本文回答一个问题**：Drake 在这个项目里到底承担了什么？哪十个细节最关键？各自把什么杠杆放大了？
>
> **配套文档**：
> * 《睿尔曼RM75-B双臂规划系统_Drake设计思想与实现剖析.md》——逐层讲 Drake 的**设计思想**与本仓落点（491 行）；
> * 《fk-tolerance.md》——FK 门槛口径的正式声明；
> * 本文是**聚焦版**：不重复思想剖析，只做「承担了什么 + 杠杆在哪」的取舍。

---

## 〇、事实基线

| 项 | 值 | 出处（可复算） |
|----|----|----------------|
| Drake 版本 | 基线 **1.55.0**（py312）· 降级 **1.51.1**（py310，本机实测档） | `versions.lock:baseline` / `versions.lock:fallback` |
| 许可约束 | Drake 硬依赖 **Mosek 11.1.2**（商业）⇒ 本机**无整数 GCS 许可** | `versions.lock:packages.mosek` |
| 代码面 | `src/rm75_drake/` 共 **38 831** 行；设备层 **8 589** 行（零 pydrake），其余 30 242 行；**49** 个文件 import pydrake | `wc -l` / `grep -rl pydrake` |
| Drake 子系统使用面 | `geometry` 17 处 · `math` 8 · `planning` 5 · `multibody.tree` 4 · `multibody.plant` 3 · `multibody.parsing` 2 · `inverse_kinematics` 1 | `grep "from pydrake"` |
| 核心 Drake 符号 | `IrisNp` · `GraphOfConvexSets` · `SceneGraphCollisionChecker` · `CollisionFilterManager` · `Parser` · `MultibodyPlant` · `SceneGraph` · `HPolyhedron` | `src/rm75_drake/**` |
| 厂商解算禁令 | **13** 条禁用接口（`versions.lock:forbidden_apis`）· **19** 条白名单；静态扫描恒跑 0 命中 | `scripts/scan_forbidden_apis.py` |

---

## 一、十个关键细节

### ① `MultibodyPlant` + `SceneGraph` 作为**唯一**几何/运动学真值源

* **Drake 机制**：模型化的 plant / scene 是碰撞、FK、雅可比、区域生成、轨迹优化的公共底座。
* **本仓落点**：`models/rm75_drake/rm75_drake.urdf`（官方 URDF 改造：速度限位修正、
  `capsule/box` 碰撞几何、`hydroelastic` 属性、基座显式 weld）+ `planning/scene.py`
  + `package_map.py`（`package://` 解析的唯一入口）。
* **最大作用**：把「厂商接口 + 参数表」换成一个**可微分、可查询、可优化**的模型，
  于是碰撞 / IK / IRIS / GCS 全部共享同一份几何 ⇒ **仿真与真机同源**
  （同一 scenario YAML，唯一差异是驱动实现）。
* **失守后果**：出现「两套几何」时，离线的「零逃逸」与真机的「末端 2.66 mm」将互相打架，无法归因。

### ② 碰撞检查器的**静默失能**陷阱 → 显式化纪律

* **Drake 机制（本项目踩过的三处）**：
  1. 障碍物几何必须**显式分配 proximity 角色**，否则碰撞检查**看不见**它——不报错，只是查不到；
  2. `CollisionCheckerParams.model` 在 1.51 / 1.55 **只接受 `RobotDiagram`**，
     传裸 `MultibodyPlant` 会抛 pybind 的 `Unable to cast ...`；
  3. `CheckConfigCollisionFree` 内部要求 `q.size() == plant.num_positions()`，
     维度不符是**进程 abort**（不是可捕获的异常）。
* **本仓落点**：`drake_compat.make_collision_checker*`（pybind 类型错 → 可读 `TypeError`）；
  `bimanual/dual_scene.py` 的**装配顺序六条硬约束**；
  `check_config_free()` 维度预检（双臂 14 / 双臂+双夹爪 18；浮动夹爪会误抬到 **32**）。
* **最大作用**：这三处都是「**不报错、只给错答案**」型陷阱。显式化 = 把**假绿灯**变成显式失败，
  这在机器人项目里比任何性能优化都值钱。
* **失守后果**：查不到障碍物 ⇒ 规划出「穿模轨迹」；维度误配 ⇒ 进程直接 abort、证据全丢。

### ③ `Parser` 的裸指针生命周期 + 「预预留 model instance」反模式

* **Drake 机制**：C++ 侧 `Parser` 只持 `MultibodyPlant*` 裸指针——plant 若在函数作用域内创建，
  函数返回后被 GC 销毁 ⇒ parser 悬垂 ⇒ 后续 `AddModels()` 直接 **SIGSEGV**。
  另：解析前 `plant.AddModelInstance()` 预预留槽位会把 `num_model_instances()` 抬高，
  反而**确定性**触发 Drake 内部 `minimum_model_instance_index_ > world` 的 DEMAND。
* **本仓落点**：`package_map.py` 的 `_PLANTS_BY_PARSER` 弱引用保活表 + `plant_for_parser()`；
  曾经的变通函数 `prepare_plant_for_parsing()` **已删除**（model instance 分配交还 Drake Parser）。
* **实测对照（唯一变量 = 是否预预留）**：1.55.0 预预留 **0/20** 成功、不预预留 **20/20**；
  1.51.1 预预留 **0/10**、不预预留 **10/10**。
* **最大作用**：这是**用 A/B 实测推翻自家「变通方案」**的样板——Drake 的 DEMAND 是确定性的，
  一个反模式只需一次对照实验就能钉死。
* **失守后果**：「看起来更稳」的 workaround 变成确定性 abort，且症状随机（崩在别处）。

### ④ `IrisNp`：把「碰撞不可行」变成**带认证的凸集**（缓存即性能命脉）

* **Drake 机制**：IRIS 在 C 空间生长内接凸多面体，随机重启次数
  （`num_collision_infeasible_samples`）决定**认证强度**。
* **本仓落点**：`planning/regions.py`
  * `RegionSpec` **完整决定**区域长什么样 ⇒ 缓存键自洽（认证强度不同 ⇒ 不同 spec）；
  * `random_seed` 固定 ⇒ 两次生成的 `A` / `b` **逐位相同**（确定性）；
  * 缓存可落盘复用，但**必须校验 URDF 的 sha256**，版本不符**拒绝复用并显式报错**
    （否则会拿旧模型的凸区域去规划新模型的运动）。
* **实测代价**：单区域 **8–18 s**（模块 docstring）／**≈5.4 s**（`plan_stats` 实测均值）
  ⇒ 端到端 P95 **10.8–12.2 s** 几乎**由 IRIS 主导**（约占一半）。
* **最大作用**：区域 = 后续 GCS 的**图顶点**。IRIS 的认证强度直接决定「零逃逸」的统计强度
  ⇒ 把「采样碰运气」换成「带认证的凸集 + 可缓存」；同时它**暴露了真正的性能瓶颈**
  （不是 GCS：GCS P95 仅 **8.9e-4 s**，凸松弛口径）。
* **失守后果**：规划延迟不可控（每次重跑 IRIS），且「零逃逸」退化成概率事件。

### ⑤ `GraphOfConvexSets.SolveShortestPath`：空间 GCS 最短路 + 稠密复检

* **Drake 机制**：`GraphOfConvexSets` 提供「起点凸集 → 终点凸集、途经若干凸集」的最短路
  （Marcucci, Umenberger, Parrilo, Tedrake, *Shortest Paths in Graphs of Convex Sets*,
  arXiv:2101.11565）——**不做**时间参数化、**不做**动力学可行。
* **本仓落点**：`planning/gcs.py`：`options.convex_relaxation = True` +
  `options.max_rounded_paths = N`（本机实测 path len = 2）⇒ **凸松弛**；
  解路径转关节空间分段线性折线后，做**密采样碰撞复检**（零逃逸为硬要求）。
* **最大作用**：把「随机采样规划」换成「图上最短路」⇒ 路径长度**可比较**、失败**可解释**；
  同时在没有 Mosek 许可的现实条件下拿到了**凸松弛的最优性近似**。
* **诚实口径**：本机无整数求解器，Drake 直接抛
  `There is no solver available that can solve the mixed-integer version of this problem`
  ⇒ 一切 GCS 数字**必须带「凸松弛」限定语**（记忆 L056），不得表述为整数 GCS 达标。

### ⑥ DiffIK 的「消失」→ 自研 DLS（用 Drake 的雅可比 + FK）

* **Drake 事实（实测）**：1.51.1 与 1.55.0 **都只有**
  `DifferentialInverseKinematicsParameters` 与 `...System / Integrator / Controller / Result / Status`，
  **没有**可单独吃该参数类的同步求解器类 ⇒ 计划里那条调用路径在两个受支持版本上**都不存在**
  （符号表 + docstring 复核，非记忆）。
* **本仓落点**：`planning/ik.py` 自带阻尼最小二乘（DLS / Levenberg-Marquardt），
  参数语义与 DiffIK 对齐（关节限位取软件软限位、名义姿态取 `nominal_posture`、
  容差取 `position_tol` / `orientation_tol`）；
  * 名义姿态固定 `[0, -0.6, 0, 0.9, 0, 0.5, 0]`（**抬肘**）——全零会让 6 轴机构退化、
    雅可比近奇异，阻尼最小二乘给出巨大关节步长又会被限位裁剪，既慢又不可复现；
  * 失败严格分类：`unreachable` / `timeout` / `seed_out_of_limits` / `soft_limit_violation`；
    目标位姿非法（NaN/Inf 等）**抛异常**而不是伪装成「解不出来」。
* **最大作用**：IK 的**预算自持且可观测**（迭代数、残差、超时都进结果）⇒ 失败**可解释**，
  直接喂给任务层的失败语义；顺带拿到**零 Drake 版本分支**。
* **失守后果**：IK 变回黑盒，「不可达 / 超时 / 起点越界」无法区分，任务层只能笼统报失败。

### ⑦ numpy-only MDH 独立正解：**不用 Drake 验证 Drake**

* **Drake 机制**：Drake 忠实载入官方 URDF，而官方 URDF 每个关节用的是**四舍五入值**
  `rpy=1.5708`（而非精确 ±π/2）。
* **本仓落点**：`kinematics/mdh.py` **只 import numpy、不 import pydrake**
  ⇒ 天然是 Drake FK 的**外部参照**；零位末端高度锚点 `0.8505 m = d1 + d3 + d5 + d7`
  = 0.2405 + 0.256 + 0.210 + 0.144（官方参数表）。
* **实测结论**：姿态误差 < 1e-15 rad（旋转部分完全一致），位置残差 **2.2407e-6 m**
  （零位 link_7 的 y 偏差 2.24065511e-06 m，带宽 ±1e-8 m）；
  把 URDF 的 rpy 全换成精确 ±π/2 后残差降到 ~1e-16 m ⇒ **残差是官方舍入的直接后果，
  不是模型缺陷**。D047 据此把 FK 门槛定为 **< 5e-6 m**（精确 ±π/2 语义变体仍 < 1e-6 m，
  错误 alpha 表须 > 1e-3 m 以保鉴别力）。
* **最大作用**：误差预算可以**按项分配**（模型来源残差 / 标定残差 / 跟踪残差各归其位），
  而不是互相甩锅；同时它让「真机末端 2.6620 mm」这个数字**有意义**——
  2.66 mm 与 2.24e-6 m 不在同一量级，不会被混为一谈。
* **失守后果**：FK 门槛变成玄学，误差无处归因。

### ⑧ 单一 `MultibodyPlant` 的双臂装配 + 最小坐标参数化（构造性满足）

* **Drake 硬约束（实测钉死，装配顺序不可改）**：
  1. 同一 plant 内**同一份 URDF 只能装一次**（`model instance names must be unique`）
     ⇒ 双臂必须用**每臂一份重命名 URDF 变体**；
  2. `parser.AddModels(url=...)` 的 URL 必须是**关键字**（位置参数会被当文件名）；
  3. `plant.WeldFrames(...)`（基座 / 夹爪挂载）**必须在 `Build()` 之前**；
  4. 障碍物几何必须在 `Build()` 前注册并**显式分配 proximity 角色**；
  5. `plant_context(...)` 必须传 root context；
  6. `CollisionCheckerParams.model` 只接受 `RobotDiagram`。
* **本仓落点**：`bimanual/model_variants.py`（生成 `rm75/rmg24_{left,right}.urdf`）、
  `bimanual/dual_scene.py`（单一 plant 装配 + q 维度预检）、
  `coordinated/parameterization.py`（**8 维参数** `x = (q_leader[7], ψ_follower[1])`
  → 14 维位形 = leader 的 FK + 常数相对变换 `X_LR` + follower 的**解析 IK**）、
  `bimanual/collision_filter.py`（`CollisionFilterManager` 程序化过滤矩阵，
  因为 Drake 解析器**不实现** `drake:disable_collision` 标签）。
* **最大作用**：
  * (a) 相对位姿固定从「14 维空间里的**零测集约束流形**」（采样几乎采不到）变成
    **构造性成立**，残差 **~1e-15 m/rad**（仿真口径 ≤ 1e-8）⇒ 这是双臂项目的**成败分水岭**；
  * (b) 单一 plant ⇒ 臂间碰撞 / 自碰撞 / 相邻体过滤在**同一次碰撞查询**中统一判定（R005），
    无需自造两套两臂逻辑；
  * (c) 过滤矩阵**可断言**（每条规则都有正例 + 反例），而不是靠标签碰运气。
* **失守后果**：双臂只能靠采样碰运气；两臂各自为政 ⇒ 互撞无处判定。

### ⑨ Toppra 重定时（外部 `toppra 0.6.11`）+ 5 ms 网格不变量

* **Drake 机制**：`pydrake.multibody.optimization.Toppra` **自带** TOPPRA
  （Hung Pham & Quang Cuong Pham, T-RO 2018），在锁定版本上**实测可用**。
* **本仓落点**：`planning/retime.py` 使用**外部** `toppra 0.6.11`
  （`SplineInterpolator` + `JointVelocityConstraint` / `JointAccelerationConstraint` +
  `TOPPRA` + `ParametrizeSpline` ⇒ 输出 `CubicSpline` ⇒ **C2 连续**），再叠加：
  * 5 ms 固定网格采样（`t_abs = t0 + k·dt`）、单调 `seq`、严格递增时刻；
  * 逐轴速度 / 加速度限幅（不复制常量，取 `trajectory.software_limits` 与自研默认值）；
  * **有限差分跳变复核**（连续曲线的极值在离散网格上会被高估）；
  * `MARGIN_BACKOFF` 逐档收紧：取第一档同时满足「离散限幅不超 + C2 复核通过」的解。
* **最大作用**：把「纯几何路径」变成**可逐拍下发的时序对象** ⇒ 真机 100 Hz × 30 min 长稳
  **180 000 拍零违规 / 抖动 P99.9 0.3145 ms**、末端跟踪误差 **2.6620 mm** 才有物理意义；
  自研部分换来的是「与 5 ms 网格 + 稠密 q 点列**直接对齐**的结果形态 + 自有不变量」。
* **诚实口径**：Drake 自带 TOPPRA 可用 ⇒ **依赖可替换**；保留外部 toppra 是选择，不是必然。

### ⑩ Drake 的「显式失败」哲学 → 稳定 reason / 退出码契约 / 可复算回归

* **Drake 机制**：DEMAND / CHECK 在前提被违反时**硬失败**（而不是静默降级）；
  模型化 + 确定性使「同一 Context ⇒ 同一轨迹」成为可依赖的工程假设。
* **本仓落点**：
  * `viz.py`——Meshcat **探测式**实现：本机 `import meshcat` 与 `from pydrake import meshcat`
    都失败（Drake wheel 内只有 `meshcat.js` 前端资源、没有 Python 服务端，PyPI 离线不可达）
    ⇒ 抛 `NotAvailableError` 并写明原因，**绝不假装已实现浏览器三维可视化**；
    兜底只做 matplotlib **2D**（本机 `mpl_toolkits.mplot3d` 导入失败，不得依赖）；
  * `gripper.py`——未标定 ⇒ `force_from_position()` 抛「未标定」，不猜力曲线；
  * `tools/verify_env.py` 退出码 **0 / 1 / 2**（参数错误前置到任何子检查与任何 Drake 导入之前，D045）；
    `tools/fetch_upstream.py --verify`：**2 = 归档未物化（环境未就绪）**、**1 = 内容不一致**；
  * `planning/trajectory.py` 的 `Trajectory` 不变量（`t_abs` 严格递增、`seq` 单调、限幅、C2）
    + `regression/golden.py` 逐点比较 + `regression/session.py` 分段 checksum
    ⇒ 真机 131 点下发序列与离线录制**逐点一致（max diff 0.0 rad）**。
* **最大作用**：Drake 的「前提不满足就硬失败」被翻译成**可执行判据**
  （稳定 reason 标签、退出码语义、SKIP ≠ PASS）⇒ 整个项目不会出现「看起来通过」的假绿灯；
  而「确定性」被翻译成**比特级可复算** ⇒ 故障可溯源、回归可守护、交付可交接。
* **失守后果**：假绿灯复发——这是机器人项目里唯一不可接受的失败模式。

---

## 二、作用机制总图

```
                    ① MultibodyPlant / SceneGraph（唯一几何真值源）
                                 │
        ┌────────────────────────┼────────────────────────┐
        ▼                        ▼                        ▼
  ②③ 装配与碰撞纪律      ④⑤⑥⑦ IRIS→GCS→DLS + 误差预算   ⑨ Toppra + 5 ms 不变量
        │                        │                        │
        └──────────┬─────────────┴────────────┬───────────┘
                   ▼                          ▼
        ⑧ 单一 plant + 最小坐标参数化（构造性满足 ~1e-15）
                   │                          │
                   └──────────┬───────────────┘
                              ▼
             ⑩ 显式失败 + 不变量 + golden 回归（可复算、可交接）
```

**杠杆排序（按「失守后污染多少下游结论」）**

1. **⑩ 显式失败 / 可复算回归**——失守即产生「假通过」（最致命）；
2. **① 唯一几何真值源**——失守即仿真 / 真机 / 优化三套几何互相打架；
3. **② 碰撞纪律**——失守即**静默漏检**障碍物；
4. **⑧ 构造性约束 + 单一 plant**——失守即双臂只能靠采样碰运气；
5. **④⑤⑥⑦ 规划链与误差预算**——失守即「路径可用但数字不可解释」。

---

## 三、与 Drake 原生路径的差距（诚实登记）

| # | 本仓自研 | Drake 原生（锁定版本实测**可用**） | 保留自研的理由 | 待办 |
|---|---------|-----------------------------------|----------------|------|
| 1 | 双臂 / 最小坐标凸区域（R⁸ 生成器） | `IrisParameterizationFunction` + `IrisZo` / `IrisNp2`（需 autodiff 签名） | numpy-only 热循环、确定性、显式降级链 | **A/B 对照**（区域体积 / 覆盖率 / 耗时） |
| 2 | 空间 GCS + 自研整形与重定时 | `GcsTrajectoryOptimization.AddRegions(list[ConvexSet], edges, order, h_min, h_max)` | 与 5 ms 网格 / 稠密 q 点列直接对齐 | **A/B 对照**（路径长度 / 逃逸数 / 工程量） |
| 3 | 外部 `toppra 0.6.11` 封装 | `pydrake.multibody.optimization.Toppra` | 自有不变量 + 5 ms 网格对齐 | **A/B 对照**（采样结果 / 耗时） |

> **方法论债**：早期决策 D014（「`AddRegions` 不可用」）与 D031（「IRIS 无法表达自定义最小坐标空间」）
> 已被 2026-11-23 的**全子模块符号普查 + docstring 语义复核**推翻——
> 原因是把「顶层 `pydrake.geometry.optimization` 成员清单里没有」误读成「不存在」，
> 而这些符号实际在 `pydrake.planning` 子模块。
> 这三条 A/B 对照是 **M002-S00 可离线完成**的动作，用数据决定保留哪条，
> 并把结论写回 `docs/architecture/`。

**另有四类物理前提缺口**（属工位条件而非软件能力）：四类物理故障注入（需人手在场）、
物理急停响应（软件急停返回 -4）、第二台机械臂接入、围栏高度余量仅 ~4 mm 的现场重标定。

---

## 四、复算命令

```bash
# Drake 侧事实：版本 / 子系统使用面 / 禁用接口
python3 tools/verify_env.py --lock-only && python3 tools/verify_env.py --check
grep -rho "from pydrake[a-zA-Z_.]*" src/rm75_drake | sort | uniq -c | sort -rn
python3 scripts/scan_forbidden_apis.py src tools scripts

# 规划链关键数字（本机 fallback 档：Drake 1.51.1 / py3.10）
python3 scripts/plan_stats.py --samples 2 --seed 0 --json
#   → 成功率 1.0；IRIS ≈5.4 s/区域（端到端 P95 由它主导）；GCS P95 ≈8.9e-4 s（凸松弛口径）

# 精度与回归
python3 -m pytest -q tests/test_mdh_fk.py tests/test_model_regression.py tests/test_regression.py
```
