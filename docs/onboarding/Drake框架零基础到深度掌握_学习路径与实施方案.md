# Drake 框架：从零基础到深度掌握的学习路径与实施方案

> **读者画像**：会一点 Python / 线性代数，但**没写过**机器人规划代码、没接触过优化求解器的人。
> **目标**：不是"看完文档"，而是**能独立判断一个机器人问题该不该用 Drake、用哪一层、
> 什么时候必须放弃 Drake 自己写**，并能对本仓（PolicyIK_drake）的每个 Drake 落点说清
> "它的机制是什么、为什么这么用、失守会怎样"。
> **写法说明**：本文的每条结论都尽量给**可点开的出处**（官方文档 / 教材章节 / 本仓文件），
> 便于边学边查；标注 `[实测]` 的是本仓或本机**真实跑过**的数字。
>
> **调研日期**：2026-12-05（所有外链均在该日可达；Drake 最新发布为 **v1.59.0 / 2026-11-17**）。

---

## 〇、先说结论：Drake 到底是什么

Drake（MIT Robot Locomotion Group）**不是**"一个规划库"，而是**一整套机器人软件的建模底座**。
它的核心可以用一句话概括：

> **把机器人写成一个数学模型（Model），让碰撞、运动学、优化、仿真、控制都在同一个模型上跑；
> 而模型的方程结构是"暴露"的（暴露给优化器），于是"运动规划"从搜索问题变成优化问题。**

因此学习 Drake 的正确顺序**不是**按 API 文档目录，而是**按四层心智模型**：

| 层 | Drake 提供什么 | 关键概念 | 本仓是否用到 |
|----|---------------|---------|------------|
| **L1 建模层** | 刚体/几何/碰撞/约束的**声明式描述** | `MultibodyPlant`、`SceneGraph`、`Parser`、URDF/SDF、`CollisionFilterManager` | ✅ 核心（唯一几何真值源） |
| **L2 数值层** | 优化与微分（**可自动微分**） | `MathematicalProgram`、`SolverInterface`、autodiff、凸/非凸求解器 | ✅ 部分（自研 DLS、GCS 凸松弛） |
| **L3 轨迹层** | 轨迹表示与几何/动力学可行 | `Trajectory`、`PiecewisePolynomial`、`KinematicTrajectoryOptimization`、`Toppra` | ✅ 部分（轨迹级 GCS/Toppra 未用，自研） |
| **L4 系统层** | 可组合的系统图与运行时 | `DiagramBuilder` / `LeafSystem` / `Diagram` / `Context` | ⚠️ 基本没用（本仓走"函数式 + 自研状态机"） |

> **给零基础的第一课**：Drake 的四层里，**L1 决定你的代码能不能"算得对"，L4 决定你能不能"跑得久"**。
> 大多数教程从 L2/L3 讲起（因为图像多），但**零基础必须先啃 L1**——否则所有优化报错都看不懂。

**和 ROS / MoveIt / gym 的定位差异（避免走错路）**：

* ROS = **通信与集成**（不负责求解）；MoveIt = **在 ROS 生态里的规划栈**（自带模型/规划/执行）；
* Drake = **模型 + 数学 + 仿真 + 控制的统一底座**（自带 `Diagram` 运行时，可整体嵌入 C++ 或 Python）；
* Drake Gym / DrakeGym = Drake 的 RL 封装（本仓**未涉及**，是 S04 之后的可选方向）。

---

## 一、权威教材与资料地图（2026-12-05 实测可达）

### 1.1 教材一（首选）：**Robotic Manipulation: Perception, Planning, and Control**

* 官方 HTML 版：<https://manipulation.csail.mit.edu/>（Tedrake，2020–2026 持续更新，Fall 2026 学期在用）
* 讲义视频：<https://www.youtube.com/channel/UChfUOAhz7ynELF-s_1LPpWg>（课程频道，含配套讲课）
* PDF 版（更新频率低）：从 <https://github.com/RussTedrake/manipulation/releases> 下载
* **章节地图（官方目录）**：

| 章 | 标题 | 与本仓的关系 |
|----|------|-------------|
| Ch1 | Introduction | 全局观（系统怎么搭） |
| Ch2 | Let's get you a robot | **建模**：URDF/关节/坐标系/惯量 → 对应 `models/rm75_drake/*.urdf`、`kinematics/mdh.py` |
| Ch3 | Basic Pick and Place | **正向/逆向运动学、雅可比** → 对应 `planning/ik.py`、`kinematics/analytic_ik.py` |
| Ch4 | Geometric Pose Estimation | 感知（本仓只有"感知适配"壳） |
| Ch5 | Bin Picking | 杂乱场景抓取 → 对应 `tasks/` 原语层 |
| **Ch6** | **Motion Planning** | **本仓主战场**（IK / 轨迹优化 / RRT / **GCS** / **IRIS** / 双臂 iiwa / 时间参数化） |
| Ch7 | Mobile Manipulation | 移动操作（本仓无） |
| Ch8 | Manipulator Control | 逆动力学/PD/阻抗 → 本仓用"关节透传 + 位置伺服"，**故意不做**力控 |
| Ch9–Ch12 | 感知/RL/软体触觉 | 进阶选读（Soft/Tactile 与 S04 的夹爪力曲线相关） |
| **附录 A** | Spatial Algebra | 空间代数（SE(3)、对数映射）——**数学补课** |
| **附录 B** | **Drake** | **Drake 专论**：pydrake、在线 Jupyter/Colab、**授权求解器**、本地运行 |
| 附录 C | DrakeGym Environments | RL 环境 |
| 附录 D | Setting up your own Manipulation Station | 搭自己的工作站 → 对应本仓"工位前提 P-01…P-07" |

* **配套 notebook（GitHub `RussTedrake/manipulation/book/<章>/`）——最值钱的一手教材** `[实测列出]`：

| 目录 | notebook | 直接对应本仓 |
|------|----------|-------------|
| `book/pick/` | `forward_kinematics.ipynb`、`jacobian.ipynb`、`qp_diff_ik.ipynb`、`pseudoinverse.ipynb`、`kinematic_tree.ipynb`、`qdot_vs_v.ipynb` | `planning/ik.py`（为什么自研 DLS）、`kinematics/analytic_ik.py` |
| `book/trajectories/` | `cspace.ipynb`、`kinematic_trajectory_optimization.ipynb`、`optimization_landscape.ipynb`、`rrt.ipynb`、**`iris_in_configuration_space.ipynb`**、**`iris_builder.ipynb`**、**`gcs_simple_2d_cspace.ipynb`**、`gcs_derivatives.ipynb` | `planning/regions.py`、`planning/gcs.py`、`planning/trajectory.py` |
| `book/robot/` | **`bimanual.ipynb`**、`simulation.ipynb`、`inspector.ipynb`、`iiwa_with_allegro.ipynb` | `coordinated/parameterization.py`、`bimanual/dual_scene.py` |

> **教材地图与本仓的匹配度极高**：Ch6 讲的 GCS/IRIS/双臂 iiwa，正是本仓 `planning/gcs.py`、
> `planning/regions.py`、`coordinated/` 的来源。**把这三章 + 对应 notebook 吃透，
> 本仓 80% 的 Drake 代码就都能自己重写一遍。**

### 1.2 教材二（补充）：**Underactuated Robotics**（Tedrake）

<https://underactuated.mit.edu/> —— 章节目录 `[实测]`：Ch10 轨迹优化、**Ch12 采样式运动规划**、
Ch14 反馈运动规划、Ch17 含接触的规划与控制、Ch18 系统辨识、Ch19 状态估计。
**用法**：当 Ch6 的某个数学推导"看不懂为什么"时来这里补；**Ch12 是 RRT 的权威解释**
（本仓用不到 RRT，但理解"为什么 GCS 是另一个范式"需要它）。

### 1.3 官方教程（Drake 仓库 `tutorials/`，v1.55.0 共 22 篇）`[实测列出]`

| 组 | 教程 | 何时学 |
|----|------|--------|
| Multibody Dynamics | `authoring_multibody_simulation`、`mathematical_program_multibody_plant`、`pyplot_animation_multibody_plant`、`rendering_multibody_plant`、`configuring_rendering_lighting`、`multibody_plant_autodiff_mass`、`hydroelastic_contact_basics`、`hydroelastic_contact_nonconvex_mesh` | 阶段 1–2 |
| Mathematical Programming | `mathematical_program`、`solver_parameters`、`updating_costs_and_constraints`、`debug_mathematical_program`、`linear_program`、`quadratic_program`、`nonlinear_program`、`sum_of_squares_optimization`、`licensed_solvers_deepnote`、`custom_gradients` | 阶段 2–3 |
| Dynamical Systems | `dynamical_systems`、`authoring_leaf_systems`、`working_with_diagrams`、`autodiff_basics` | 阶段 6（进阶） |

在线浏览：<https://drake.mit.edu/tutorials/index.html>；仓库：
<https://github.com/RobotLocomotion/drake/tree/master/tutorials>

### 1.4 API 文档地图（pydrake 共 20 个模块）`[实测列出]`

`pydrake`：`all` `autodiffutils` `common` `examples` `forwarddiff` **`geometry`** `gym` `lcm`
`manipulation` **`math`** **`multibody`** `perception` **`planning`** `polynomial` `solvers`
`symbolic` **`systems`** `trajectories` `tutorials` `visualization`
（本仓实际 import 的加粗）—— 文档入口 <https://drake.mit.edu/pydrake/index.html>，
C++ 侧 <https://drake.mit.edu/doxygen_cxx/index.html>。

### 1.5 示例与社区

* Gallery：<https://drake.mit.edu/gallery.html>（官方示例入口：`examples/kuka_iiwa_arm`、`examples/manipulation_station`、hydroelastic 等）`[实测]`
* 提问渠道 `[实测]`：GitHub issues（缺陷/需求）/ discussions（用法求助）；StackOverflow 的
  `drake` 标签**只读**（官方已不再受理新问题）；Drake Developers Slack 需邮件申请。
* **版本对位** `[实测]`：v1.53.0 (2026-05-15) → **v1.55.0 (2026-07-15，本仓基线)** →
  v1.56.0 (2026-08-14) → v1.57.0 (2026-09-10) → v1.58.0 (2026-10-15) →
  **v1.59.0 (2026-11-17，当前最新)**。本仓基线落后 4 个版本——见 §六 升级建议。
* **官方支持矩阵** `[实测]`：Ubuntu 24.04 + Python **3.12–3.15**（pip/binary/APT）、
  Ubuntu 26.04 + 3.12–3.15、macOS 26/27、Amazon Linux 2023；**明确写"Drake 不定期在
  Anaconda 上测试"**——本仓规划环境跑在 conda `drake_dev` 里，属"官方不保证"区域，值得留意。
* **许可坑** `[实测，本仓已踩]`：Drake 硬依赖 **Mosek 11.1.2**（商业）⇒ 无 Mosek 许可时
  **整数版 GCS 直接抛异常**（`There is no solver available that can solve the mixed-integer
  version of this problem`）⇒ 本仓所有 GCS 数字都是**凸松弛口径**。

---

## 二、阶段化学习路径（零基础 → 深度掌握）

> 时间预算是**在职投入**（每天 2–3 小时）的估计；每阶段都以"能做出一个可验收的小东西"结束，
> 不以"读完"结束。**每个阶段都给出本仓的落点**——这是本仓最大的优势：**有 3.9 万行真实代码当教具**。

### 阶段 0（半天）：装上、跑通、拿到反馈闭环

* **目标**：30 分钟内看到第一个 Drake 模型动起来；建立"**报错先看 docstring**"的习惯。
* **教材**：Drake `installation.html`；教材附录 B（pydrake + **在线 Jupyter/Colab**，**不必先装环境**）。
* **动手**：
  1. `pip install drake`（官方支持 py3.12+）；或先用 **Google Colab**（附录 B 有现成 notebook）零安装体验；
  2. 跑通本仓 `python3 tools/verify_env.py --check` 与 `bash scripts/ci.sh fast`（本机 fallback 档：`[实测]` PASS=20 SKIP=0 FAIL=0）；
  3. 跑 `python3 scripts/plan_stats.py --samples 2 --seed 0 --json`，看懂输出的每个字段。
* **验收**：能解释"Drake 版本 / Python 版本 / 求解器许可"三件事如何影响你能跑什么。
* **常见坑**：conda 混装导致 `mpl_toolkits.mplot3d` 之类导入失败（本仓实测踩过，见 §四 #10）。

### 阶段 1（3–5 天）：建模层——让机器人变成可查询的数学对象

* **目标**：能徒手写出一个 `MultibodyPlant` + `SceneGraph`，加载 URDF，查 FK、查碰撞、查雅可比。
* **教材**：教材 Ch2（Let's get you a robot）；官方 `authoring_multibody_simulation`、
  `pyplot_animation_multibody_plant`；附录 A（空间代数）。
* **动手（按顺序）**：
  1. `MultibodyPlant` + `SceneGraph` + `Parser`：加载 URDF → 打印关节数、位置变量数；
  2. `CalcRelativeTransform` 求 FK；`CalcJacobian` 求雅可比；`MakeConvexHull` 把 STL 转凸包；
  3. `SceneGraphCollisionChecker`：查碰撞；**故意不分配障碍物角色** → 观察"查不到"的静默失能；
  4. `CollisionFilterManager` 建过滤矩阵（相邻体放行、夹爪指 vs 被抓物体放行）。
* **本仓落点（边学边读源码）**：`package_map.py`（`package://` 解析 + plant 保活）、
  `planning/scene.py`（单臂装配）、`bimanual/dual_scene.py`（双臂装配六条硬约束）、
  `bimanual/collision_filter.py`（程序化过滤矩阵）、`models/rm75_drake/*.urdf`（改造版 URDF）。
* **验收**：能说清"为什么本仓要生成 `rm75_left/right.urdf` 变体"（答：同一 plant 内同名 model instance 不允许重复）。
* **常见坑**：见 §四 #1/#2/#3/#4/#5。

### 阶段 2（3–5 天）：运动学与 IK——可达性、雅可比、奇异与失败语义

* **目标**：理解"逆解不是唯一解"、"为什么零位会退化"、"IK 失败为什么必须可解释"。
* **教材**：教材 Ch3 + `book/pick/*.ipynb`（`forward_kinematics` / `jacobian` / `qp_diff_ik` /
  `pseudoinverse` / `qdot_vs_v`）；官方 `multibody_plant_autodiff_mass`（可微分计算）。
* **动手**：
  1. 手写阻尼最小二乘（DLS）：`Δq = Jᵀ(JJᵀ + λ²I)⁻¹ e`，比较 λ=0 与 λ>0 的行为；
  2. 在**零位**与**抬肘姿态**各算一次雅可比条件数 → 复现本仓为什么禁用全零名义姿态；
  3. 读 Drake 的 `DifferentialInverseKinematics*` **docstring**，查清"1.51.1/1.55.0 还有没有
     可单独使用的同步求解器类"（答：**没有** ⇒ 本仓才自研 DLS，见 `planning/ik.py` 模块 docstring）。
* **本仓落点**：`planning/ik.py`（自研 DLS + 失败分类 + 软限位复核）、
  `kinematics/analytic_ik.py`（闭式解析 IK，双臂参数化用）、
  `kinematics/mdh.py`（numpy-only 正解，**不用 Drake 验证 Drake**）。
* **验收**：能解释本仓 FK 门槛为什么是 **< 5e-6 m** 而不是 < 1e-6 m（官方 URDF `rpy=1.5708` 舍入残差 **2.2407e-6 m**）。

### 阶段 3（5–7 天）：优化与轨迹——把"运动"写成优化问题

* **目标**：会用 `MathematicalProgram`/`KinematicTrajectoryOptimization` 表达一个运动问题，
  并知道**为什么本仓没有直接用它**。
* **教材**：教材 Ch6 前半（IK as constrained optimization、kinematic trajectory optimization、
  optimization landscape、local minima）；官方 `mathematical_program`、`quadratic_program`、
  `nonlinear_program`、`solver_parameters`、`debug_mathematical_program`。
* **动手**：
  1. 用 `MathematicalProgram` 写一个"到目标位姿的最小范数 IK"；
  2. 故意从坏种子出发，观察**局部极小**——这解释了教材为何强调 optimization landscape；
  3. 读 `KinematicTrajectoryOptimization` 的 docstring，看它是否覆盖本仓需求
     （结论：**能用**，但本仓为 5 ms 网格/稠密点列自研，见 §五）；
  4. 读教材 `Time-optimal path parameterizations`（TOPPRA）与 `pydrake.multibody.optimization.Toppra` docstring
     （**Drake 自带 TOPPRA**；本仓用外部 `toppra 0.6.11`，属**可替换**选择）。
* **本仓落点**：`planning/trajectory.py`（轨迹不变量）、`planning/retime.py`（TOPPRA + 5 ms 网格 +
  `MARGIN_BACKOFF`）、`coordinated/trajectory.py`。
* **验收**：能写出"轨迹对象必须满足哪些不变量"清单（`t_abs` 严格递增、`seq` 单调、限幅、C2）。

### 阶段 4（5–7 天）：区域与 GCS——把"碰撞不可行"变成凸集

* **目标**：理解 IRIS 生成的凸集是什么、GCS 为什么能在凸集图上求最短路、凸松弛意味着什么。
* **教材**：教材 Ch6 后半（GCS / convex decomposition / **IRIS in Configuration Space** /
  **IRIS Builder** / GcsTrajOpt examples / bimanual iiwa）；notebook
  `iris_in_configuration_space.ipynb`、`iris_builder.ipynb`、`gcs_simple_2d_cspace.ipynb`。
* **动手**：
  1. 跑 IRIS：**亲手感受单个区域 5–18 s** `[实测：plan_stats 实测均值 ≈5.4 s]`；
  2. 用 **IRIS Builder**（网页工具）交互式生成一个区域，理解"种子 + 认证强度"两个旋钮；
  3. 在 2D 配置空间里跑 `GcsTrajectoryOptimization`，与本仓"空间级 GCS"对照；
  4. 读 `IrisParameterizationFunction` / `IrisZo` / `IrisNp2` 的 docstring ⇒ 发现
     **Drake 其实支持在自定义参数化空间里长区域**（本仓 D031 的早期判断已被推翻）。
* **本仓落点**：`planning/regions.py`（`RegionSpec` / `RegionCache` / sha256 校验 / 确定性）、
  `planning/gcs.py`（`GraphOfConvexSets` 空间最短路 + `convex_relaxation=True` + 密采样复检）、
  `coordinated/regions.py`（自研 R⁸ 凸区域）。
* **验收**：能说出"为什么端到端 P95（10.8–12.2 s `[实测]`）由 IRIS 主导，而 GCS 只要 8.9e-4 s `[实测]`"。

### 阶段 5（3–5 天）：双臂与约束——把"约束"从采样变成构造

* **目标**：掌握"零测集约束流形"的问题与**参数化**解法；理解双臂碰撞为什么必须在同一 plant 里判。
* **教材**：教材 Ch6 的 **bimanual iiwa** 小节 + `book/robot/bimanual.ipynb`；教材 Ch5（Bin Picking）。
* **动手**：
  1. 在 2D/3D 里做一次"两指夹持并保持相对位姿"的采样规划 ⇒ 体会采不到；
  2. 用 leader FK + 常数变换 + follower 解析 IK 做参数化 ⇒ 残差掉到 ~1e-15；
  3. 在**同一 plant** 里装两台机械臂（用**改名的 URDF 变体**），做臂间碰撞过滤。
* **本仓落点**：`coordinated/parameterization.py`（8 维参数 → 14 维位形，构造性满足）、
  `coordinated/planner.py`、`bimanual/dual_scene.py`、`bimanual/sync_exec.py`、
  `bimanual/consistency.py`（共同点一致 ≠ 相对位姿保持，**语义别混**）。
* **验收**：能解释本仓为什么不把"相对位姿"写成软约束，而要参数化掉。

### 阶段 6（进阶/选读，3–5 天）：系统层、autodiff、接触、RL

* **目标**：知道 Drake 还能做什么（本仓暂时没用的部分），以便在需求变化时**知道去哪里找**。
* **教材**：官方 `dynamical_systems` / `authoring_leaf_systems` / `working_with_diagrams` /
  `autodiff_basics`；教材 Ch8（Manipulator Control）、Ch11（RL）、附录 C（DrakeGym）；
  官方 `hydroelastic_contact_basics`（接触建模）。
* **动手**：把 `bimanual/sync_exec.py` 的同步语义与 Drake `Diagram` 的多端口/时序对照；
  读 `MultibodyPlant` 的 autodiff 批量求导能力（`multibody_plant_autodiff_mass`）。
* **本仓落点**：`src/rm75_drake/device/`（**零 pydrake** 的真机层）——
  明确对比"Drake 的 Diagram 时序模型"与"本仓自研状态机"的取舍。

---

## 三、反向索引表：概念 → 本仓落点 → 教材 → 官方 API（学习时按这张表跳）

| Drake 概念 | 本仓落点 | 教材章节 | 官方 API（drake.mit.edu/pydrake/…） |
|-----------|----------|---------|-----------------------------------|
| `MultibodyPlant` / `SceneGraph` | `planning/scene.py`、`bimanual/dual_scene.py` | Ch2 | `multibody.plant.html` / `geometry.html` |
| `Parser` + `package://` | `package_map.py` | Ch2 | `multibody.parsing.html` |
| 碰撞检查器 + 过滤矩阵 | `bimanual/collision_filter.py`、`drake_compat.py` | Ch2 | `geometry.html`（`SceneGraphCollisionChecker`、`CollisionFilterManager`） |
| FK / 雅可比 | `kinematics/mdh.py`、`planning/ik.py` | Ch3、`book/pick/*.ipynb` | `multibody.plant.html` |
| DiffIK / 全局 IK | `planning/ik.py`（自研 DLS 的由来） | Ch3、Ch6 | `multibody.inverse_kinematics.html` |
| 轨迹不变量 | `planning/trajectory.py` | Ch6 | `trajectories.html` |
| 时间参数化（TOPPRA） | `planning/retime.py` | Ch6「Time-optimal path parameterizations」 | `multibody.optimization.html` |
| IRIS（配置空间凸集） | `planning/regions.py`、`coordinated/regions.py` | Ch6「IRIS in Configuration Space」 | `geometry.optimization.html`、`planning.html` |
| GCS（凸集图最短路） | `planning/gcs.py` | Ch6「Graphs of Convex Sets」 | `geometry.optimization.html` |
| 双臂 / 参数化空间 | `coordinated/parameterization.py`、`bimanual/model_variants.py` | Ch6「bimanual iiwa」、`book/robot/bimanual.ipynb` | `planning.html`（`IrisParameterizationFunction`） |
| 可视化 | `viz.py`（Meshcat 探测式 + 2D 兜底） | 附录 B | `visualization.html` |
| Diagram / Context（本仓未用） | —（对照 `device/` 自研状态机） | 附录 B | `systems.html` |

---

## 四、真实陷阱清单（本仓**亲手踩过**的 10 个，附源码位置）

> 这 10 条是本仓相对教材的**增量价值**：教材不写"别人踩过的坑"，而这里每条都有文件与数字。

| # | 陷阱 | 症状 | 本仓处置 | 出处 |
|---|------|------|---------|------|
| 1 | `Parser` 不保活 plant（裸指针） | 函数返回后 `AddModels()` 直接 **SIGSEGV** | 弱引用保活表 + `plant_for_parser()` | `package_map.py` |
| 2 | 解析前预预留 model instance | **确定性 abort**（`minimum_model_instance_index_ > world`） | 删除变通函数；A/B 实测 0/20 vs **20/20** | `drake_compat.py` |
| 3 | `CollisionCheckerParams.model` 只吃 `RobotDiagram` | pybind `Unable to cast ...` | 工厂函数转成可读 `TypeError` | `drake_compat.py` |
| 4 | `CheckConfigCollisionFree` 的 q 维度不符 | **进程 abort**（不可捕获） | `check_config_free()` 维度预检（14/18/32） | `bimanual/dual_scene.py` |
| 5 | 障碍物未显式分配 proximity 角色 | **静默查不到碰撞** | 装配顺序写死 + 文档化 | `bimanual/dual_scene.py` |
| 6 | 同一 plant 内同名 URDF 只能装一次 | `model instance names must be unique` | 每臂一份 URDF 变体 | `bimanual/model_variants.py` |
| 7 | `DifferentialInverseKinematics` 求解器类已下线 | 计划里的调用路径不存在 | 自研 DLS（预算自持、失败可分类） | `planning/ik.py` |
| 8 | IRIS 单区域 5–18 s | 端到端 P95 被 IRIS 主导 | `RegionCache` + 确定性种子 + sha256 校验 | `planning/regions.py` |
| 9 | 无 Mosek 许可 | 整数 GCS 直接抛异常 | 一律凸松弛，**数字必须带限定语** | `planning/gcs.py` |
| 10 | Meshcat 无服务端 / `mpl_toolkits.mplot3d` 导入失败 | 三维可视化不可用 | 探测式 `NotAvailableError` + **纯 2D** 兜底 | `viz.py` |

**外加两条元教训**：
* **看 docstring + 查符号表，不要靠记忆**——本仓曾把"`pydrake.geometry.optimization` 顶层清单里没有
  `GcsTrajectoryOptimization`"误读成"不存在"，而它其实在 `pydrake.planning`（D014/D031 均由此推翻）。
* **凡是要"绕过"框架约束的写法，先做一次 A/B 实测**——如上 #2：一次对照就钉死一个反模式。

---

## 五、高效学习方法（工程化，可直接照做）

### 5.1 三遍读码法（每个 Drake 落点 30–60 分钟）

1. **第一遍·契约**：这个模块对外承诺什么？输入/输出/不变量/失败语义（`FAILURE_REASONS` 这类稳定标签）。
2. **第二遍·口径**：数值常量从哪来（**唯一真相源**）？门槛是多少？谁在用这个数字？
3. **第三遍·失守**：如果 Drake 行为变化/版本升级，哪一行会先炸？有没有测试钉住它？

### 5.2 "一概念一实验"最小闭环

每个概念写一个 **≤30 行**的脚本 + **一条断言**（可复算、可入库）。本仓已有现成范式：

```bash
python3 tools/verify_env.py --check          # 环境口径
python3 scripts/plan_stats.py --samples 2 --seed 0 --json   # 规划链数字
python3 scripts/collect_evidence.py --checks prereq        # 声明式证据
python3 -m pytest -q tests/test_mdh_fk.py tests/test_model_regression.py
```

**纪律**：任何你写进文档的数字，必须有一条命令能复算它（这是本仓 `docs/evidence/` 的规矩，也是最省时间的习惯）。

### 5.3 反向索引驱动学习

不要"读完教材再动手"，而是**按 §三 的反向索引表逐格攻克**：
一个概念 → 教材 1 章 → notebook 1 个 → 本仓 1 个文件 → 1 个实验 → 1 条断言。
闭环后立刻在索引表里打勾。**这比通读教材快 3–5 倍**，因为每一步都有"完成"的客观标志。

### 5.4 主动制造"反例"

Drake 的坑几乎全是**静默**的。最有效的学习动作是**故意做错**：

* 不分配障碍物角色 → 看碰撞查询"全通过"；
* 用零位做 IK → 看雅可比退化；
* 把 q 维度改错 → 看进程 abort；
* 删掉 `RegionCache` → 看端到端延迟翻倍。

**每次"故意的错"都写进笔记**（本仓 `.gsd/KNOWLEDGE.md` 的 L0xx 台账就是干这个的）。

### 5.5 版本意识

Drake **每 4–6 周发一个版本** `[实测：1.53→1.59 共 6 个 release / 半年]`。
学习时**永远以"当前锁定版本"的 docstring 为准**，不要照抄博客/旧教程里的 API。

---

## 六、与本仓的衔接：哪些该交给 Drake、哪些保持自研、哪些还没做

| 能力 | Drake 原生 | 本仓现状 | 建议 |
|------|-----------|---------|------|
| 建模/碰撞/滤波 | ✅ 成熟 | ✅ 已用 | **保持**（唯一几何真值源） |
| IK | `DifferentialInverseKinematics*`（求解器类已下线） | 自研 DLS | **保持自研**（预算自持、失败可分类），但定期核对上游是否恢复 |
| 区域生成 | `IrisNp`（单臂）/ `IrisParameterizationFunction`+`IrisZo`（参数化空间） | 单臂用 `IrisNp`；双臂自研 R⁸ | **做 A/B 对照**（区域体积/覆盖率/耗时），用数据定去留 |
| GCS | 轨迹级 `GcsTrajectoryOptimization` **可用** | 空间级 `GraphOfConvexSets` + 自研整形/重定时 | **做 A/B 对照**（路径长度/逃逸数/工程量） |
| 重定时 | `pydrake.multibody.optimization.Toppra` **可用** | 外部 `toppra 0.6.11` | **做 A/B 对照**（5 ms 采样一致性） |
| 轨迹优化 | `KinematicTrajectoryOptimization` **可用** | 未用 | 阶段 3 评估是否可替代自研整形 |
| 系统层（Diagram/Context） | ✅ 成熟 | 基本未用（自研状态机 + 5 ms 执行环） | **保持自研**（真机时序与厂商透传要求决定） |
| 可视化 | Meshcat（本机无服务端） | 探测式 + 2D 兜底 | S04 决策：换机器还是书面落定不可得原因 |
| 接触/力控 | hydroelastic / 逆动力学 | 未建模 | 与 S04「夹爪 u→N 力曲线」一起评估 |

**升级建议**：本仓基线 1.55.0（2026-07-15）落后最新 1.59.0（2026-11-17）**4 个版本** `[实测]`。
建议**在 M002 现场工作之前先做一次「1.55.0 → 1.59.0」的离线升级评估**（改 `versions.lock` +
constraints + 镜像 + 跑 `ci.sh fast` 全档 + 复算 golden 指纹），把"版本漂移"的风险提前暴露；
升级后需重新确认 §四 十条陷阱是否仍成立（尤其 #3/#7 这类 pybind/符号表相关项）。

---

## 七、深度掌握的验收标准（自检清单）

达到"完全深度掌握"= 能**独立回答**下面 12 个问题（每题都能给出文件/命令级证据）：

1. Drake 的四层心智模型是什么？本仓用了哪几层？
2. 为什么"同一 plant 内同名 URDF 只能装一次"？本仓怎么绕？
3. `Parser` 为什么会导致 SIGSEGV？怎么修？
4. 为什么 `CollisionCheckerParams.model` 必须是 `RobotDiagram`？
5. 障碍物角色没分配会怎样？为什么这是"静默失能"？
6. 官方 URDF 的 `rpy=1.5708` 带来多大 FK 残差？为什么门槛是 5e-6 m？
7. 为什么全零名义姿态会让 IK 变慢又不可复现？抬肘姿态是什么？
8. DiffIK 的参数类还在，为什么求解器路径不存在了？本仓因此自研了什么？
9. IRIS 生成的到底是什么？认证强度由什么决定？单个区域多贵？
10. GCS 在凸集图上求的是什么？凸松弛与整数 GCS 差在哪、影响哪些结论口径？
11. 相对位姿固定为什么在 14 维空间里是"零测集"？参数化怎么把它变构造性？
12. 本仓哪三处是"自研 vs Drake 原生"的未决项？A/B 对照该比哪几个指标？

> **达标标志**：能独立完成 §二 阶段 1–5 的任一阶段验收，并能把新同事在 **1 小时内** 带到
> "能读懂本仓 `planning/gcs.py` 的失败语义"这一步。

---

## 八、12 周实施排期（在职投入，每周 8–12 小时）

| 周 | 阶段 | 产出 | 验收 |
|----|------|------|------|
| W1 | 阶段 0 | 环境可复现脚本 + 术语表 | `verify_env --check` 通过；能解释三条环境约束 |
| W2–W3 | 阶段 1 | 最小建模实验（URDF/碰撞/过滤） | 写出一个"故意不分配角色→静默失能"的负例并入测试 |
| W4 | 阶段 1 收尾 | 本仓 `scene.py`/`dual_scene.py` 读码笔记 | 讲清六条装配硬约束的来源 |
| W5–W6 | 阶段 2 | DLS 实验 + IK 失败分类表 | 复现零位退化；解释 5e-6 m 门槛 |
| W7–W8 | 阶段 3 | 轨迹优化入门 + `Trajectory` 不变量清单 | 用 `MathematicalProgram` 写一个 IK 优化并对拍 |
| W9–W10 | 阶段 4 | IRIS/GCS 实验 + IRIS Builder 笔记 | 解释端到端 P95 的构成；给出一张"凸集图"手绘图 |
| W11 | 阶段 5 | 双臂参数化实验 | 在本仓场景上复现 ~1e-15 残差 |
| W12 | 阶段 6 + 收口 | A/B 对照方案 + 升级评估方案 | 产出可执行的 M002-S00 行动清单 |

**每周末的"验收物"一律进仓库**（`docs/` 或 `tests/`），不留个人笔记——这是把学习变成
**可交接资产**的唯一方式（也符合本仓"证据入 git"的纪律）。

---

## 九、资料速查（全部 `[实测]` 2026-12-05 可达）

| 用途 | 地址 |
|------|------|
| 教材（首选） | <https://manipulation.csail.mit.edu/> |
| 教材 PDF / notebook 源码 | <https://github.com/RussTedrake/manipulation> |
| 教材视频 | <https://www.youtube.com/channel/UChfUOAhz7ynELF-s_1LPpWg> |
| 补充教材 | <https://underactuated.mit.edu/> |
| Drake 官方教程 | <https://drake.mit.edu/tutorials/index.html> |
| pydrake API | <https://drake.mit.edu/pydrake/index.html> |
| 安装 / 支持矩阵 | <https://drake.mit.edu/installation.html> |
| 示例 Gallery | <https://drake.mit.edu/gallery.html> |
| 社区 | GitHub issues / discussions；StackOverflow `drake` 标签（只读）；Developers Slack（需申请） |
| 发布与版本 | <https://github.com/RobotLocomotion/drake/releases> |

**本仓配套**（读完即用）：

| 文档 | 用途 |
|------|------|
| `docs/architecture/Drake在本项目的实际应用_十个关键细节.md` | Drake 在本仓承担的 10 个关键点 × 杠杆 |
| `docs/architecture/睿尔曼RM75-B双臂规划系统_Drake设计思想与实现剖析.md` | 491 行逐层思想剖析 |
| `docs/architecture/fk-tolerance.md` | FK 门槛口径（5e-6 m / 2.2407e-6 m）的正式声明 |
| `docs/evidence/README.md` | 证据索引与复算命令 |
| `.gsd/KNOWLEDGE.md` | 踩坑台账（L001–L061；Drake 相关见 **L055**「官方 URDF 舍入残差」、**L056**「本机无整数 GCS 求解器」、**L058**「Drake API 可用性必须做全子模块符号普查 + docstring 语义确认」） |
