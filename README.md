# QuadControl Lab v2.0

> 一个基于**物理建模 → 动力学仿真 → 闭环控制验证**的四旋翼飞行控制研究平台。
>
> **当前阶段：Phase 1 — Mathematical Foundation Freeze（数学基础冻结，无仿真/控制代码）**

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

| 编号 | 目标 | 计划阶段 |
|---|---|---|
| ① | 四旋翼刚体动力学模型 | Phase 2 |
| ② | 电机与混控模型 | Phase 3 |
| ③ | 姿态控制 | Phase 3 |
| ④ | 高度控制 | Phase 4（归 `controllers/position`） |
| ⑤ | 三维位置控制 | Phase 4 |
| ⑥ | 状态估计接口 | Phase 5 |
| ⑦ | 自动化验证体系 | 贯穿各阶段，Phase 6 收口 |

### 最终用途

* 科研作品展示
* GitHub 开源展示
* 导师申请材料

---

## 技术路线

```
Phase 0  架构初始化         ✅ 目录 / 坐标冻结 / 参数规范 / 架构与验证文档   (1b78665)
   │
Phase 1  数学基础冻结        ✅ 当前：docs/theory/ 六份公式文档 + 参数接口设计
   │                          + 数值参数分离 + pyproject.toml
   │
Phase 2  参数装载 + 物理内核  core/params 实现 + V1–V11 校验；core/state；core/dynamics
   │                          门禁：悬停平衡、自由落体、矩阵/四元数恒等式
   │
Phase 3  执行机构 + 内环      core/motor · core/mixer · controllers/rate · controllers/attitude
   │                          门禁：分配↔电机互逆 (S-42)、速率/姿态阶跃
   │
Phase 4  高度 + 三维位置环    controllers/position（含高度环）
   │
Phase 5  状态估计接口        估计器协议 + 理想直通实现
   │
Phase 6  验证与实验          场景库 · 鲁棒性/蒙特卡洛 · 回归基线 · 图表与材料
```

> Phase 2 及以后为**建议排期**，待项目负责人确认（Phase 1 重新定义了阶段划分）。
> **方法学约束**（贯穿全阶段）：先数学 → 再测试 → 后实现。

---

## 当前阶段说明（Phase 1 — Mathematical Foundation Freeze）

### 本阶段**已完成**

* **数学基础冻结** —— `docs/theory/`：
  * `coordinate_convention.md`：ENU / FLU / Hamilton 四元数 / 旋转矩阵方向，
    含公式 C-1…C-24，每条公式标注**变量意义 / 单位 / 坐标系**；
  * `state_definition.md`：**13 维状态 `[p, v, q_wb, ω_b]`** 冻结；
  * `rigid_body_dynamics.md`：Newton-Euler 方程完整推导（公式 D-1…D-22）；
  * `motor_model.md`：推力 `T = k_T ω²` 与反扭矩 `Q = k_Q ω²` 冻结（公式 M-1…M-17）；
  * `mixer_model.md`：**X 布局 + 分配矩阵 A 及其解析逆**（公式 X-1…X-19）；
  * `assumption.md`：模型假设 A-01…A-12、未来扩展 E-01…E-09、一致性风险 R-1…R-6。
* **参数加载接口设计** —— `core/params/`：值对象、异常分类（映射 V1–V11）、
  装载协议与函数签名**已冻结**；实现刻意留空（Phase 2）。
* **数值参数与物理参数分离** —— 新增 `configs/simulation_params.yaml`。
* **工程管理** —— 新增 `pyproject.toml`（元数据、依赖、pytest/ruff/mypy 配置）。
* **结构变更**：`quad_params.yaml` schema → `2.2.0`（冻结 X 布局；旋翼位置改为派生量；
  按裁决确认 `com_offset`、电机时间常数，并新增 `mixer.saturation_strategy` /
  `allocator_output`）；**高度控制归 `controllers/position`**，不新增 `altitude` 目录。
* **Phase 1 审核裁决已同步**（AS-1 准静态电机 / AS-2 质心重合 / AS-3 限幅 /
  **AS-4 可行性与失败策略** / SA-3 缩放 / `n = ω²` / 参数分文件冻结 / 旋翼位置派生 /
  baseline 标识 / 参数值延后配置）→ ADR **D-018…D-027**，
  并新增装载期校验 **V12 / V13 / V14** 与验证条目 **S-35**。

### 本阶段**明确不做**（按任务书要求）

* ❌ 控制器代码 / PID
* ❌ 动力学代码
* ❌ 仿真代码
* ❌ YAML 解析与参数校验实现
* ❌ 任何未经负责人确认的物理参数数值

### 运行说明

**当前仓库仍无任何可运行功能**：

* `core/params/load_params()` 与 `load_simulation_params()` **一律抛
  `NotImplementedError`**（Phase 1 只冻结接口）；
* `core/state`、`core/dynamics`、`core/motor`、`core/mixer`、`controllers/*`、
  `simulation/*`、`experiments/` 仍仅由 `.gitkeep` 占位，尚无 `__init__.py`；
* `configs/quad_params.yaml` 中**所有物理数值仍为 `null`**（刻意的：schema 已冻结，
  数值待负责人确认）。

> 唯一可验证的事实：`import core.params` 可成功，且调用其函数会得到
> `NotImplementedError`。

---

## 仓库结构

```
QuadControl-Lab-v2/
├── README.md
├── pyproject.toml                # 工程管理：元数据 / 依赖 / pytest / ruff / mypy
├── .gitignore
├── configs/
│   ├── quad_params.yaml          # 唯一【物理】参数来源（schema 2.1.0，数值待确认）
│   └── simulation_params.yaml    # 唯一【数值方法】参数来源（provisional）
├── docs/
│   ├── theory/                   # ★ Phase 1：数学基础冻结（公式权威来源）
│   │   ├── coordinate_convention.md
│   │   ├── state_definition.md
│   │   ├── rigid_body_dynamics.md
│   │   ├── motor_model.md
│   │   ├── mixer_model.md
│   │   └── assumption.md
│   ├── architecture.md           # 分层架构 / 模块关系 / 数据流 / ADR / 开放问题
│   ├── coordinate_system.md      # 工程速查摘要（权威性已让渡给 docs/theory/）
│   ├── parameter_management.md   # 单源管理与禁止硬编码规范
│   └── validation_plan.md        # 数学/对称性/单元/闭环验证计划
├── core/
│   ├── params/                   # ★ Phase 1：参数加载接口（README + schema.py 骨架）
│   ├── state/                    # Phase 2
│   ├── dynamics/                 # Phase 2
│   ├── motor/                    # Phase 3
│   └── mixer/                    # Phase 3
├── controllers/
│   ├── attitude/                 # Phase 3
│   ├── rate/                     # Phase 3
│   └── position/                 # Phase 4（含高度环）
├── simulation/
│   ├── integrator/               # Phase 2
│   └── environment/              # Phase 2
├── experiments/                  # Phase 6
├── tests/{unit,physics,regression}/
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
| [`docs/architecture.md`](docs/architecture.md) | 分层架构、模块职责、依赖规则、数据流、ADR、开放问题 |
| [`docs/parameter_management.md`](docs/parameter_management.md) | 单一数据源、禁止硬编码清单、校验规则 V1–V11 |
| [`docs/validation_plan.md`](docs/validation_plan.md) | 验证条目与冻结公式的映射、阶段门禁 |
| [`core/params/README.md`](core/params/README.md) | 参数装载接口契约 C1–C10 |

---

## Phase 1 审核裁决（已同步进文档）

| 裁决 | 内容 | 决策 | 落点 |
|---|---|---|---|
| **AS-1** | **准静态电机模型** | D-018 | `assumption.md` A-06/A-09；校验 **V13**；`first_order_time_constant_s = 0.0` |
| **AS-2** | **质心与机体系原点重合** | D-019 | `assumption.md` A-02；校验 **V12**；`com_offset_body_m = [0,0,0]` |
| **AS-3** | **执行机构限幅模型**（转速上下限 / 推力非负 / 不可反转） | D-020 | `assumption.md` A-08 |
| **SA-3** | **整体缩放**饱和策略，`α* = min(max(1,α_lo), α_hi)` | D-021 | `mixer_model.md` §6.3 |
| **AS-4** | **可行性与失败策略（N-8 最终裁决）**：上限越界允许 SA-3 缩放；下限越界若正比例缩放无法修复，**禁止 clip、禁止静默修改**，必须返回 **`AllocationFailure`** 并记录 `requested_wrench` / `raw_allocation_n0` / `violation_index` / `failure_reason` | D-024 | `mixer_model.md` §6.3.3（算法 + P-1/P-2）与 §6.4（契约） |
| **n = ω²** | **分配器输出转速平方**，不开方 | D-022 | `mixer_model.md` §6.3.4；`motor_model.md` §5.4 |
| **分文件** | **物理参数与数值参数分离冻结**，键空间不得重叠 | D-023 | `parameter_management.md` §2（SEP-1…SEP-4）；校验 **V14** |
| **派生量** | 旋翼位置**确认为** `arm_length_m` 派生量，不存储（N-10） | D-025 | `mixer_model.md` §2.1（公式 X-3/X-4） |
| **baseline** | `simulation_params.yaml` **保留 baseline 标识**（`status: baseline` + `baseline_id`）（N-6） | D-026 | `simulation_params.yaml` `meta` |
| **延后配置** | 物理参数数值（N-1）与 `omega_min/max`（N-9）统一留到 **Phase 2 前配置阶段** | D-027 | `quad_params.yaml` `meta.pending_items` |

> 这些裁决顺带**消解**了原风险 R-1（状态维度冲突）、R-2（质心偏移）、R-3（饱和未定）、
> R-7（SA-3 下限边界）。其中 R-7 的边界**并未消失**，而是被明文规定为行为：
> SA-3 是符号保持的，对 `n⁰ᵢ < ω_min²` 数学上无法修复 ⇒ **返回 `AllocationFailure`**。

---

## 待负责人确认事项

**A. 已裁决延后（不再是待议项）**

物理参数数值（mass / inertia / `arm_length_m` / `k_T` / `k_Q` / **`gravity_mps2`** /
增益 / 限幅）与 `omega_min_radps` / `omega_max_radps` 统一留到 **Phase 2 前配置阶段**
（N-1 / N-9 / D-027）。在此之前 `null` 仍是**硬错误**（校验 V1），任何仿真都无法启动。

**B. 仍未决定的工程事项**

* **N-11**：`AllocationFailure` 在上层的**处置策略**（控制器降级 / 场景终止 / 记录并继续）——
  分配器本身已冻结为"只负责如实报告"；
* **N-7**：参考/指令向量定义、`SimulationParams` 装载归属；
* **O-7** `results/` 产物格式与命名；
* **O-9** 开源许可证（**属法律决策，因此仓库与 `pyproject.toml` 均未添加 LICENSE**）；
* **O-10** 是否引入 CI 及"参数污染检查"是否作为门禁。

完整清单见 [`docs/architecture.md`](docs/architecture.md) §10。

---

## 汇报诚信要求

引用本项目仿真结果时**必须**同时说明：这是**仿真**而非实物数据；所依据的假设编号
（`assumption.md` A-01…A-12）；**Phase 5 之前状态反馈是理想的**（A-12）；
参数文件 `schema_version` 与内容哈希；对应 git commit；以及**未通过**的验证条目。

---

## 许可

尚未确定（见开放问题 O-9）。
