# QuadControl Lab v2.0

> 一个基于**物理建模 → 动力学仿真 → 闭环控制验证**的四旋翼飞行控制研究平台。
>
> **当前阶段：Phase 5 — 系统级验证准备与架构收敛（652 项测试通过）**
>
> 控制链**已完整**：`Position/Altitude → OuterLoopCommand → Attitude → AttitudeCommand →
> Rate → Wrench → Allocation → Motor → Dynamics → State`，并且**全链路闭环验证已通过**
> （Phase 4-6）。本阶段**不新增控制算法**，只做**架构审计 / 验证体系整理 / 开放项收敛**。

---

## 项目简介

QuadControl Lab v2.0 从零重构一个面向**科研与验证**的四旋翼飞控研究平台。它关心的
不是"让飞机飞起来"，而是：

* 动力学模型是否**数学正确**、**符号无歧义**；
* 执行机构与控制器链路是否**守恒、互逆、可验证**；
* 控制律的性能是否由**可复现的实验数据**支撑，而不是几条好看的曲线。

因此本项目把"验证"当作第一等公民：每个模块都必须先写清数学关系、再设计测试、
最后才实现代码。

> **v2.0 是全新重构**：不复用旧 QuadControl 项目的代码。旧版仅作为经验参考，
> 不修改、不引用。

---

## 长期目标

| 编号 | 目标 | 计划阶段 | 状态 |
|---|---|---|---|
| ① | 四旋翼刚体动力学模型 | Phase 2 | ✅ 完成 |
| ② | 电机与混控模型 | Phase 3 | ✅ 完成（Phase 2 内） |
| ③ | 姿态控制 | Phase 3 | ✅ 完成 |
| ④ | 高度控制 | Phase 4（归 `controllers/position`） | ✅ 完成 |
| ⑤ | 三维位置控制 | Phase 4 | ✅ 完成 |
| ⑥ | 状态估计接口 | Phase 5（**原路线图**） | ⏳ **未开始**——当前 Phase 5 做的是审计与收敛，不是估计器 |
| ⑦ | 自动化验证体系 | 贯穿各阶段，Phase 6 收口 | 🔄 进行中（652 项测试；回归基线待 Phase 6） |

### 最终用途

* 科研作品展示
* GitHub 开源展示
* 导师申请材料

---

## 技术路线

```
Phase 0  架构初始化         ✅ 目录 / 坐标冻结 / 参数规范 / 架构与验证文档   (1b78665)
   │
Phase 1  数学基础冻结        ✅ docs/theory/ 六份公式文档 + 参数接口设计
   │                          + 数值参数分离 + pyproject.toml
   │
Phase 2  物理内核            ✅ core/params · core/state · core/dynamics
   │                          · core/motor · core/mixer
   │                          门禁：悬停平衡、自由落体、四元数恒等式、分配↔电机互逆
   │
Phase 2.5 开源飞控架构调研     ✅ docs/reference_projects/ 四份对比分析
   │
Phase 2.6 基准物理配置冻结     ✅ docs/reference/baseline_vehicle.md
   │                          + configs/quad_params.yaml 基准值
   │
Phase 3A  姿态控制接口设计       ✅ AC-1…AC-40 冻结（D-033…D-037）
   │
Phase 3B  内环控制              ✅ controllers/rate · controllers/attitude · controllers/pipeline
   │                          含 anti-windup 接口（AllocationFeedback, D-034）
   │                          冻结设计 D-038…D-052（含 D-051 基线 kp_att = 0.1·kp_rate）
   │
Phase 3C  内环闭环验证           ✅ experiments/closed_loop_verification.py + 20 项物理验证（D-053）
   │
Phase 4   高度 + 三维位置环      ✅ controllers/position（含高度环，CF-7）
   │                          接口 D-056 · 数学 D-057 · 控制器 D-058 · 参数 D-059 · 落盘 D-060
   │
Phase 4-6 外环闭环验证           ✅ experiments/outer_loop_verification.py + 28 项物理验证（D-061）
   │
Phase 5   系统级验证准备与收敛     ← 当前：架构审计 · 验证矩阵 · 开放项收敛（不新增算法）
   │
Phase 6  验证与实验             ⏳ 积分器 · 场景库 · 扰动/噪声 · 蒙特卡洛 · 回归基线 · 图表与材料
```

> **方法学约束**（贯穿全阶段）：先数学 → 再测试 → 后实现。
>
> ⚠️ **路线图编号已两次变义，引用时注意**：原路线图的 Phase 5 是"状态估计接口"，
> 而**当前 Phase 5 是审计与收敛**；原 Phase 3"内环控制"实际拆成了 3A/3B/3C，
> Phase 4 拆成了接口/数学/参数/实现/验证多轮。**估计器仍未开始。**

---

## 当前阶段说明（Phase 5 — 系统级验证准备与架构收敛）

### Phase 5 本阶段交付（**不新增任何控制算法**）

| 交付 | 内容 |
|---|---|
| [`docs/control/phase5_architecture_audit.md`](docs/control/phase5_architecture_audit.md) | **架构一致性审计**：控制链完整图 + 逐层（输入/输出/状态/参数来源/禁止依赖）表 + **用 AST 对真实源码做的可复现检查** |
| [`docs/control/verification_matrix.md`](docs/control/verification_matrix.md) | **验证体系矩阵**：按"验证对象 \| 测试 \| 覆盖 \| 未覆盖"分类；并**分表**列出**已证明**与**未证明**（禁止扩大结论） |
| [`docs/control/phase5_open_items.md`](docs/control/phase5_open_items.md) | **开放项清理**：D-001…D-061 全量归并为 Closed / Deferred / Rejected（另列 Frozen，以免禁令被误读为待办） |
| `tests/source_scan.py` | **测试结构整理**：把散落在 6 处的"AST 去 docstring 后扫描源码"合并为**单一实现**（行为/断言/测试数均未变） |

### Phase 5 审计结论（一句话）

> **已证明**：接口**一致**、符号**正确**、时序**正确**、链路**闭合**，且在**列举工况**上符合冻结设计。
> **未证明**：**Lyapunov 稳定**、**全局吸引域**、**抗扰性能**、**噪声鲁棒性**、**真实飞行性能**。
>
> 详见 [`verification_matrix.md`](docs/control/verification_matrix.md) §3 / §4。

### Phase 5 发现的问题（按任务书"发现问题即停止并报告"规则）

* **`P5-O-1`（架构违反冻结，类别 B，已报告未修改）**：
  `controllers/attitude/controller.py` 与 `controllers/rate/controller.py` 各有**模块级**
  `from core.params import ...`，而冻结裁决（**D-038 / AT-3 / AT-41**）明确要求
  `controllers/**` **不得** `import core.params`。因 `core/params/__init__.py` **急切**导入
  `ParamLoader`，任何对该包的导入都会**传递性加载装载器**。
  **严重度已实测界定**：import 期**无文件 I/O**，且 `ParamLoader` **不可**从控制器取到——
  属**结构性契约违反**，非功能泄漏。**修法与裁决见审计文档 §6.1。**
* `P5-O-5`（**流程缺口**）：Phase 4-1…4-6 的六轮裁决**未正式登记进 ADR**——
  建议并入已延期的 `P3B3D-O-1` 由负责人统一处理。

### Phase 4 已完成（外环）

| 交付 | 内容 | ADR |
|---|---|---|
| 接口设计 | `PositionReference` / `AltitudeReference` / `OuterLoopCommand`；**首次显式定义推力输出契约**（消解 RC-8 空档） | D-056 |
| 外环数学 | 误差、增益、力向量、倾角约束、Gram–Schmidt 姿态参考、平行退化 | D-057 |
| 控制器数学 | 状态、时序、条件积分（冻结不清零）、零推力退化、**一致性证明** | D-058 |
| 参数与装配 | 键集、量纲、CH/DV/ST、装配边界、`yaw_ref` 裁决 | D-059 |
| 参数落盘 | 两组类型化；`max_thrust_N` 填充；**schema 2.4.0**；新增校验 **V15** | D-060 |
| 闭环验证 | 全链路闭环 + 28 项物理验证；**发现并修复**姿态参考 180° 偏航缺陷 | D-061 |

> ⚠️ **基线边界（沿用 Phase 4-6 的诚实标注）**：基线的**偏航权限**
> （悬停时可行纯偏航力矩 `≈0.196 N·m`）**远低于** `torque_limit_body_Nm = 5.0 N·m`，
> 故悬停附近**偏航实际不可执行**（分配失败被记录、不修复）。
> 高度/位置任务不受影响。**属冻结基线特性，未修改**（`P4-6-O-1`）。

### Phase 3 已完成（内环）

| 交付 | 内容 | ADR |
|---|---|---|
| 速率环 | `controllers/rate/`（PID + FF + 限幅 + 陀螺项；**唯一积分器**） | D-038…D-040 |
| 姿态环 | `controllers/attitude/`（P + 限幅；**无积分**、无 D 项） | D-041…D-044 |
| 编排边界 | `controllers/pipeline.py`（只编排、无状态、无控制律） | D-052 |
| 闭环验证 | `experiments/closed_loop_verification.py` + 20 项物理验证 | D-053 |

### Phase 2.6 已完成（基准物理配置冻结）

| 交付 | 内容 |
|---|---|
| `docs/reference/baseline_vehicle.md` | ★ **基准仿真四旋翼**：参数表（值/单位/物理意义/来源类别）+ **全部推导**（惯量、`kT`、`kQ`、`omega_max`）+ 自洽性检查 + 两份配置的 **SHA-256**（复现规范 SEP-3） |
| `configs/quad_params.yaml` | 物理量 + 控制组均已填入；每个值带单位与来源注释；**标注 `simulation baseline` / `not physical identification`**；`meta.status = confirmed`（CF-15） |
| `tests/unit/test_baseline_config.py` | 把文档里的**推导用代码重算**，并把"标注"与"哈希记录"变成**可执行约束** |

**基准的四个设计目标（已精确命中，且由测试锁定）**：

| 目标 | 设计值 | 实际 |
|---|---|---|
| 悬停转速 `ω_hover` | `500` rad/s | `500.000000` ✅ |
| 推重比 `TWR` | `4.0` | `4.000000000` ✅ |
| 扭矩-推力比 `ρ_TQ` | `0.02` m | `0.020000000` m ✅ |
| 悬停归一化指令 `u_hover` | `0.5` | `0.500000000` ✅ |

### Phase 2 已完成（物理内核）

| 模块 | 内容 | 对应公式 |
|---|---|---|
| `core/params/` | 参数装载与校验 **V1–V14**、契约 C1–C10、内容哈希溯源 | `parameter_management.md` §5 |
| `core/state/` | **13 维状态**、姿态代数（旋转矩阵/四元数/欧拉角）、流形归一化与漂移监控 | S-1…S-7'、C-9…C-24 |
| `core/dynamics/` | **Newton-Euler 刚体状态方程**（含陀螺耦合项） | D-1…D-20 |
| `core/motor/` | 推力/反扭矩、反作用扭矩符号、显式限幅、悬停解 | M-2…M-19 |
| `core/mixer/` | **X 布局几何派生**、分配矩阵及解析逆、**SA-3 可行性策略 + `AllocationFailure`** | X-3…X-24 |

* **测试体系**：`pytest` **652 项**全部通过；`ruff check` 与 `mypy` 均无问题。
  分布：`tests/unit/` **518**（10 文件）· `tests/physics/` **134**（5 文件）·
  `tests/regression/` **0**（**空**，Phase 6 建立）。
  验证条目覆盖 M-01…M-13、S-01…S-04、S-21、S-22、S-30、S-32、S-33、S-34、S-35、
  S-40、S-41、S-42，以及基准自洽性检查。
* **N-11 裁决已同步**：分配器只返回 `AllocationResult` / `AllocationFailure`；
  控制层禁积分累积 + anti-windup 接口；实验层记录四字段；三层禁止
  自动隐藏失败 / 自动 clip / 自动终止实验（`mixer_model.md` §6.5 / D-028）。

### 本阶段**明确不做**（按任务书要求）

* ❌ 新控制算法（MPC / LQR）
* ❌ PID 调参优化
* ❌ 状态估计器（EKF 等）——**仍未开始**
* ❌ trajectory planner
* ❌ 电机动力学 / 气动模型
* ❌ `simulation/integrator`（积分器）——Phase 6
* ❌ 为改善曲线而修改参数

### 运行说明

```bash
python -m pytest -q          # 652 passed
python -m ruff check .       # All checks passed!
python -m mypy               # Success: no issues found in 48 source files
```

> ✅ **`configs/quad_params.yaml` 已是一份冻结的仿真基准**（Phase 2.6）。
> 八个必需物理量（mass / inertia / arm_length / gravity / kT / kQ / omega_min / omega_max）
> 均已填入，每个值都标注了**单位**与**来源性质**（设计选择 / 公式推导 / 标准常量）。
>
> ⚠️ **它是 `simulation baseline`，不是 `not physical identification` 的替代**——
> 准确地说：**这是仿真基准，不是对真实飞行器的物理辨识**。没有任何数值经过测量，
> 因此**不得**被引用为某型实机的实测特性或 datasheet 值。
> 全部推导、单位、物理意义与选择依据见
> [`docs/reference/baseline_vehicle.md`](docs/reference/baseline_vehicle.md)。
>
> `null` 即硬错误的守卫**未被削弱**——它只是在这份文件上已无物可拒。
> 该守卫仍由 in-memory 测试覆盖（`test_loader__null_required_field__reports_missing` 等）。
>
> `tests/fixtures.py` 的合成夹具参数**仍然保留**：它用于以与基准**不同**的数值
> 验证物理恒等式，从而避免测试与基准互相"证明"。

---

## 仓库结构

```
QuadControl-Lab-v2/
├── README.md
├── pyproject.toml                # 工程管理：元数据 / 依赖 / pytest / ruff / mypy
├── .gitignore
├── configs/
│   ├── quad_params.yaml          # 唯一【物理】参数来源（schema 2.4.0，物理量 + 控制组均已确认）
│   └── simulation_params.yaml    # 唯一【数值方法】参数来源（provisional）
├── docs/
│   ├── theory/                   # ★ Phase 1：数学基础冻结（公式权威来源）
│   │   ├── coordinate_convention.md
│   │   ├── state_definition.md
│   │   ├── rigid_body_dynamics.md
│   │   ├── motor_model.md
│   │   ├── mixer_model.md
│   │   └── assumption.md
│   ├── control/                  # ★ Phase 3–5：控制设计与验证（17 份文档）
│   │   ├── phase5_architecture_audit.md     # ← Phase 5 架构审计
│   │   ├── verification_matrix.md           # ← Phase 5 验证矩阵
│   │   ├── phase5_open_items.md             # ← Phase 5 开放项
│   │   └── …（接口 / 设计 / 决策记录 / 验证）
│   ├── architecture.md           # 分层架构 / 模块关系 / 数据流 / ADR（D-001…D-061）/ 开放问题
│   ├── coordinate_system.md      # 工程速查摘要（权威性已让渡给 docs/theory/）
│   ├── parameter_management.md   # 单源管理与禁止硬编码规范（V1–V15）
│   └── validation_plan.md        # 数学/对称性/单元/闭环验证计划
├── core/
│   ├── params/                   # ✅ 参数加载接口 + 校验 V1–V15 + 契约 C1–C10
│   ├── state/                    # ✅ Phase 2：13 维状态 + 姿态代数
│   ├── dynamics/                 # ✅ Phase 2：刚体状态方程
│   ├── motor/                    # ✅ Phase 2：电机与桨模型
│   └── mixer/                    # ✅ Phase 2：几何派生 + SA-3 控制分配
├── controllers/
│   ├── reference.py              # ✅ 环间契约对象（AllocationFeedback / AttitudeCommand / OuterLoopCommand …）
│   ├── pipeline.py               # ✅ Phase 3B：编排边界（只编排，无控制律）
│   ├── rate/                     # ✅ Phase 3B：速率环（唯一积分器）
│   ├── attitude/                 # ✅ Phase 3B：姿态环（无积分）
│   └── position/                 # ✅ Phase 4：高度环 + 三维位置环（CF-7）
├── simulation/
│   ├── integrator/               # ⏳ Phase 6（仍为 .gitkeep）
│   └── environment/              # ⏳ Phase 6（仍为 .gitkeep）
├── experiments/                  # ✅ Phase 3C / 4-6：最小内环闭环 + 全链路闭环验证
├── tests/
│   ├── fixtures.py               # ★ 合成夹具参数（明确标注非本机参数）
│   ├── source_scan.py            # ★ Phase 5：AST 源码扫描的单一实现
│   ├── unit/                     # ✅ 518 项
│   ├── physics/                  # ✅ 134 项（含内环与全链路闭环）
│   └── regression/               # ⏳ Phase 6（空，仅 .gitkeep）
└── results/
```

---

## 核心约定速查

| 项目 | 约定 |
|---|---|
| 世界系 | **ENU**（x 东，y 北，z 天），右手系，重力 `[0,0,-g]` |
| 机体系 | **FLU**（x 前，y 左，z 上），右手系，推力沿 `+z_b` |
| 四元数 | Hamilton 约定，标量优先 `[w,x,y,z]`，`q_wb` 表示 body → world |
| 旋转矩阵 | `R_wb` = body → world，`v_w = R_wb·v_b`，禁止隐式转置 |
| 姿态运动学 | `q̇_wb = ½·q_wb ⊗ [0, ω_b]`，`ω_b` 在机体系 |
| 欧拉角 | ZYX 内旋，**仅作派生输出**，不进入核心状态 |
| **状态** | **13 维 `[p, v, q_wb, ω_b]`**，位于流形 `ℝ³×ℝ³×S³×ℝ³`（`dim=12` 嵌入 `ℝ¹³`） |
| **机架** | **X 布局**，编号 `0=FR, 1=FL, 2=RL, 3=RR`，`spin = [-1,+1,-1,+1]` |
| **分配矩阵** | `w = A·n`，`n = ω²`（对 `n` **线性**，对 `ω` 非线性） |
| **分配器输出** | **`n = ω²`**（不输出 `ω`；开方在 `core/motor`） |
| **饱和策略** | **SA-3 整体缩放** + **P-2 不可实现检测**：`α* = min(max(1,α_lo), α_hi)`；不可修复则返回 **`AllocationFailure`**（禁止 clip / 静默修改） |
| **电机模型** | **准静态**（`first_order_time_constant_s = 0`，硬约束） |
| **质心** | 与机体系原点**重合**（`com_offset_body_m = [0,0,0]`） |
| 单位 | 全平台 SI，角度一律弧度，单位写入键名后缀 |
| 参数 | 物理与数值**分文件**（冻结）；禁止硬编码；`null` 即报错 |
| 浮点 / 随机 | `float64`；种子必须显式传入 |

详见 [`docs/theory/coordinate_convention.md`](docs/theory/coordinate_convention.md)。

---

## 文档索引

| 文档 | 内容 |
|---|---|
| [`docs/theory/coordinate_convention.md`](docs/theory/coordinate_convention.md) | ★ 坐标与姿态数学定义（权威，含推导） |
| [`docs/theory/state_definition.md`](docs/theory/state_definition.md) | ★ 13 维状态冻结定义与派生量 |
| [`docs/theory/rigid_body_dynamics.md`](docs/theory/rigid_body_dynamics.md) | ★ Newton-Euler 推导与状态方程 |
| [`docs/theory/motor_model.md`](docs/theory/motor_model.md) | ★ 推力/反扭矩模型与饱和 |
| [`docs/theory/mixer_model.md`](docs/theory/mixer_model.md) | ★ X 布局与分配矩阵（含解析逆） |
| [`docs/theory/assumption.md`](docs/theory/assumption.md) | ★ 模型假设、扩展路线、一致性风险 |
| [`docs/reference/baseline_vehicle.md`](docs/reference/baseline_vehicle.md) | ★ **基准仿真四旋翼**：参数表、推导、自洽性检查、复现哈希 |
| [`docs/reference_projects/controller_design_reference.md`](docs/reference_projects/controller_design_reference.md) | ★ 开源飞控架构横向对比（PX4 / Crazyflie / gym-pybullet-drones） |
| [`docs/architecture.md`](docs/architecture.md) | 分层架构、模块职责、依赖规则、数据流、ADR、开放问题 |
| [`docs/parameter_management.md`](docs/parameter_management.md) | 单一数据源、禁止硬编码清单、校验规则 V1–V14 |
| [`docs/validation_plan.md`](docs/validation_plan.md) | 验证条目与冻结公式的映射、阶段门禁 |
| [`core/params/README.md`](core/params/README.md) | 参数装载接口契约 C1–C10 |

---

## Phase 1 审核裁决（已同步进文档）

> 完整裁决表见 `docs/architecture.md` §10.2 与 ADR **D-018…D-029**。
> 摘要：**AS-1** 准静态电机（V13）· **AS-2** 质心重合（V12）· **AS-3** 执行机构限幅 ·
> **AS-4** 可行性与失败策略（`AllocationFailure`，禁止 clip / 静默修改）·
> **SA-3** 整体缩放 · **n = ω²** 输出 · 参数分文件（V14）· 旋翼位置派生 ·
> baseline 标识 · 参数值延后配置 · **N-11 上层处置契约**（`mixer_model.md` §6.5 / D-028）。

> 这些裁决顺带**消解**了原风险 R-1（状态维度冲突）、R-2（质心偏移）、R-3（饱和未定）、
> R-7（SA-3 下限边界）。其中 R-7 的边界**并未消失**，而是被明文规定为行为：
> SA-3 是符号保持的，对 `n⁰ᵢ < ω_min²` 数学上无法修复 ⇒ **返回 `AllocationFailure`**。

---

## 待负责人确认事项

**A. 已解决：基准物理配置（N-1 / N-9 / D-027）**

Phase 2.6 已冻结仿真基准，八个必需物理量全部填入（见
[`docs/reference/baseline_vehicle.md`](docs/reference/baseline_vehicle.md)）。
四个设计目标被**精确命中**并已由测试锁定：悬停转速 `500 rad/s`、
推重比 `4.0`、扭矩-推力比 `0.02 m`、悬停指令 `0.5`。
两份配置的 SHA-256 已记录在该文档 §4（复现规范 SEP-3）。

> **仍未被验证的是"真实车辆"的数值行为**——因为本基准**不是**物理辨识。
> 若要支持关于真实平台的结论，需要**实测数据 + 辨识方法 + 误差界**，
> 并作为**新的独立基准**引入（新 `baseline_id` / 新哈希），而不是修改本文件。

**B. Phase 2 实现澄清（需复核，`docs/architecture.md` §12）**

* **CL-1**：V1 只对 schema 中声明为**必需**的字段强制（可选字段允许 `None`）。
* **CL-2**：V11 具体化为 `kQ/kT` 量纲检查 + **悬停可达性**检查。
* **CL-3**：分配器比较使用显式容差 `ALLOCATION_TOLERANCE_RADPS2`，
  且**成功路径**把落在容差内的分量吸附到边界，使输出**严格**满足 `n ∈ 𝒩`。
  （这是跨模块契约缺陷修复：否则缩放输出残留 `-7.8e-11`，`core.motor` 会直接拒绝。）

**C. 仍未决定的工程事项**

* **N-7**：参考/指令向量定义、`SimulationParams` 装载归属；
* **N-12**：anti-windup 接口的正式签名（语义已冻结为 `allocation_ok: bool`，属 Phase 3）；
* **O-7 / O-9 / O-10**：`results/` 产物格式；**许可证**（仍未创建 LICENSE）；CI 门禁
  ——三者**已裁决不阻塞 Phase 2**（D-029）。

完整清单见 [`docs/architecture.md`](docs/architecture.md) §10。

---

## 汇报诚信要求

引用本项目仿真结果时**必须**同时说明：这是**仿真**而非实物数据；所依据的假设编号
（`assumption.md` A-01…A-12）；**状态反馈是理想的**（A-12 —— **估计器至今未实现**，
故这是一个仍然有效的限制，不是历史陈述）；参数文件 `schema_version` 与内容哈希；
对应 git commit；以及**未通过**的验证条目。

**并且必须区分**（详见 [`docs/control/verification_matrix.md`](docs/control/verification_matrix.md) §3/§4）：

* **已证明**：接口一致 · 符号正确 · 时序正确 · 链路闭合（在**列举工况**上）；
* **未证明**：**Lyapunov 稳定** · **全局吸引域** · **抗扰性能** · **噪声鲁棒性** ·
  **真实飞行性能**。

> **禁止扩大结论**：轨迹收敛是**证据**，不是**稳定性证明**。本项目**未构造任何
> Lyapunov 函数**，**未声明任何吸引域**，被控对象是**仿真基线**（准静态电机、
> 无气动阻力、无传感器噪声），且闭环使用的是**验收用 RK4**——按 **D-054** 该积分器
> **禁止**被提升为 `simulation/integrator`。

---

## 许可

尚未确定（见开放问题 O-9）。
