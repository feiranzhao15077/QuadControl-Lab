# 系统架构 (System Architecture)

> **状态: DRAFT (Phase 0 架构设计稿，待负责人评审冻结)**
> 文档版本: `2.0.0`
> 本文描述 Phase 0 确立的**分层结构、模块职责、依赖规则与数据流**。
> 文中标注 `DRAFT` 的接口与数据结构**尚未冻结**，不得作为实现依据。

---

## 1. 定位与设计原则

QuadControl Lab v2.0 是一个基于**物理建模 → 动力学仿真 → 闭环控制验证**的四旋翼
飞行控制研究平台。它不是一个飞控固件，也不是一个可视化玩具；它的产物是
**可复现的实验结论 + 可验证的数学模型 + 可审阅的测试证据**。

### 设计原则（P1–P7）

| 编号 | 原则 | 具体含义 |
|---|---|---|
| P1 | **单一数据源** | 所有物理参数只来自 `configs/quad_params.yaml`（见 `docs/parameter_management.md`） |
| P2 | **符号零歧义** | 坐标系、四元数、旋向、符号全部冻结并文档化（见 `docs/coordinate_system.md`） |
| P3 | **数学优先** | 每个模块先写数学关系 → 再设计测试 → 最后实现（见 `docs/validation_plan.md`） |
| P4 | **纯函数内核** | 动力学 / 电机 / 混控是无副作用的纯函数，便于单元测试与解析验证 |
| P5 | **依赖单向** | 依赖关系无环、方向单一；底层绝不反向依赖上层 |
| P6 | **可复现** | 固定随机种子、固定步长、记录参数哈希与代码版本；随机性必须显式声明 |
| P7 | **可验证** | 每个模块都必须有对应的数学验证或物理对称性验证，不接受"看起来对" |

---

## 2. 分层架构 (Layered View)

```
┌──────────────────────────────────────────────────────────────────────┐
│  L5  实验与展示层        experiments/            results/            │
│      场景编排、批量扫描、图表、实验记录                                  │
├──────────────────────────────────────────────────────────────────────┤
│  L4  仿真运行层          simulation/integrator/  simulation/environment/ │
│      时间推进、积分器、环境力与扰动                                      │
├──────────────────────────────────────────────────────────────────────┤
│  L3  控制层              controllers/rate/  controllers/attitude/     │
│                          controllers/position/  ← 含高度环 (CF-7)      │
│      闭环控制律（最内环 → 最外环）                                       │
├──────────────────────────────────────────────────────────────────────┤
│  L2  执行机构层          core/motor/   core/mixer/                    │
│      电机转速↔推力/扭矩、期望力矩↔各旋翼指令（控制分配）                     │
├──────────────────────────────────────────────────────────────────────┤
│  L1  物理内核层          core/dynamics/   core/state/                 │
│      刚体动力学、状态容器与坐标系变换、状态估计接口                          │
├──────────────────────────────────────────────────────────────────────┤
│  L0+ 参数装载层          core/params/                                 │
│      唯一参数装载接口（Phase 1 冻结接口签名，Phase 2 实现）                  │
├──────────────────────────────────────────────────────────────────────┤
│  L0  参数层              configs/quad_params.yaml                     │
│                          configs/simulation_params.yaml               │
│      唯一来源，物理参数与数值参数分文件（YAML 不是代码，L0 不被任何模块        │
│      "依赖"，而是通过统一装载接口注入）                                     │
└──────────────────────────────────────────────────────────────────────┘
         横向支撑:  tests/ (unit · physics · regression)   docs/   docs/theory/
```

### 依赖方向规则 (Architecture Rules)

| 规则 | 内容 |
|---|---|
| **A1** | 依赖只能**自上而下**：L5 → L4 → L3 → L2 → L1。 |
| **A2** | **禁止反向依赖**：`core/` 的任何模块不得 import `controllers/`、`simulation/`、`experiments/`。 |
| **A3** | **禁止循环依赖**：出现环即视为架构缺陷，必须重构而非绕过。 |
| **A4** | 控制器只依赖 `core/state`（接口），**不得**直接依赖 `core/dynamics` 的积分细节。 |
| **A5** | `tests/` 与 `experiments/` 允许依赖任何层；生产代码不得 import 它们。 |
| **A6** | 物理参数只能"注入"，不得在模块内部自行读取配置文件（保证测试可注入参数集）。 |
| **A7** | **只有 `core/params/` 允许接触文件系统**读取参数；其他模块一律接收参数对象。 |
| **A8** | `core/params/` 是**叶子模块**：不得 import `core/` 其他子包，也不得 import 任何上层。 |

> A6/A7 的落地方式：装载发生在**入口处**（`experiments/` 或测试夹具），
> 调用 `core/params/` 的接口，而后逐层以**显式参数对象**传递。这样单测无需触碰
> 文件系统，且"参数从哪来"在调用链上始终可见。
>
> **R1 — `core/params/` 的自洽性要求**：它是唯一允许读文件的模块，因此它必须
> **不包含任何物理计算**（派生量归 `core/motor/`、`core/mixer/`）。
> 详见 `core/params/README.md` 契约 C10。

---

## 3. 目录 ↔ 模块职责映射

| 路径 | 层 | 职责 | 明确**不做**的事 |
|---|---|---|---|
| `configs/quad_params.yaml` | L0 | **唯一物理参数来源**（schema v2.1.0） | 不放数值方法参数；不放派生量 |
| `configs/simulation_params.yaml` | L0 | **唯一数值方法参数来源**（步长、积分器、种子、日志） | 不含任何物理量 |
| `core/params/` | L0+ | 唯一参数装载接口：值对象、异常分类、装载协议 | **不实现**物理计算与派生量；不 import 上层 |
| `core/state/` | L1 | 状态容器与校验、坐标系/四元数变换、状态估计**接口** | 不做积分，不做控制，不做传感器噪声模型 |
| `core/dynamics/` | L1 | 四旋翼刚体动力学：由 `(状态, 总推力, 机体力矩, 扰动力/力矩)` 计算状态导数 | 不决定推力如何产生（那是 motor/mixer），不做积分 |
| `core/motor/` | L2 | 电机+桨模型：指令/转速 → 推力与反扭矩（含饱和） | 不做控制分配，不做姿态解算 |
| `core/mixer/` | L2 | 控制分配：期望 wrench → 各旋翼转速（含可实现性判定） | 不建模电机动态，不做饱和以外的控制器逻辑 |
| `controllers/rate/` | L3 | 角速率环 → 机体力矩指令 | 不直接产生旋翼指令（交给 mixer） |
| `controllers/attitude/` | L3 | 姿态环 → 角速率参考 | 不使用欧拉角作为内部状态 |
| `controllers/position/` | L3 | 3D 位置环 + **高度环** → 推力 + 姿态参考（级联） | 不做状态估计（**CF-7：高度控制归此包**） |
| `simulation/integrator/` | L4 | 定步长积分器，纯步进函数；四元数再归一化 | 不含任何四旋翼物理假设 |
| `simulation/environment/` | L4 | 重力、风/扰动、地面效应、传感器噪声注入 | 不修改参数文件 |
| `experiments/` | L5 | 场景编排、批量参数扫描、指标计算、产物写出 | 不实现控制律或物理模型 |
| `results/` | L5 | 实验产物目录（图、数据、指标） | 不作为输入被代码读取 |
| `docs/theory/` | 横向 | **数学基础冻结文档**（公式权威来源，Phase 1） | 不描述工程实现细节 |
| `tests/unit/` | 横向 | 数学原语与模块级正确性 | 不做闭环实验 |
| `tests/physics/` | 横向 | 物理不变量与对称性验证 | 不做性能指标评估 |
| `tests/regression/` | 横向 | 基线回归（黄金数据比对） | 不替代单元测试 |

> **注意（Phase 1 更新）：** 目前**唯一**存在 Python 模块的目录是 `core/params/`
> （接口骨架，实现留空）。`core/state`、`core/dynamics`、`core/motor`、`core/mixer`、
> `controllers/*`、`simulation/*`、`experiments/` **仍仅由 `.gitkeep` 占位**，
> 尚无 `__init__.py`，不构成可安装包。

---

## 4. 模块关系图 (Module Relations)

```mermaid
graph TD
    CFG["configs/quad_params.yaml<br/>(L0 物理参数唯一源)<br/>configs/simulation_params.yaml<br/>(L0 数值参数唯一源)"]
    PLOAD["core/params<br/>(L0+ 唯一参数装载接口)"]

    subgraph L1["L1 物理内核"]
        STATE["core/state<br/>状态容器 · 坐标系变换 · 估计接口"]
        DYN["core/dynamics<br/>刚体动力学 f(x,u,d)"]
    end

    subgraph L2["L2 执行机构"]
        MOTOR["core/motor<br/>电机+桨模型"]
        MIXER["core/mixer<br/>控制分配"]
    end

    subgraph L3["L3 控制"]
        RATE["controllers/rate<br/>角速率环"]
        ATT["controllers/attitude<br/>姿态环"]
        POS["controllers/position<br/>3D 位置环 + 高度环"]
    end

    subgraph L4["L4 仿真运行"]
        INT["simulation/integrator<br/>积分器"]
        ENV["simulation/environment<br/>重力·风·扰动·噪声"]
    end

    EXP["experiments<br/>场景编排与指标"]

    CFG --> PLOAD
    PLOAD -. 参数对象注入 .-> STATE
    PLOAD -. 参数对象注入 .-> DYN
    PLOAD -. 参数对象注入 .-> MOTOR
    PLOAD -. 参数对象注入 .-> MIXER
    PLOAD -. 参数对象注入 .-> RATE
    PLOAD -. 参数对象注入 .-> ATT
    PLOAD -. 参数对象注入 .-> POS

    STATE --> DYN
    STATE --> RATE
    STATE --> ATT
    STATE --> POS
    MOTOR --> MIXER
    DYN --> INT
    ENV --> INT

    POS --> ATT
    ATT --> RATE
    RATE --> MIXER
    MIXER --> MOTOR
    MOTOR --> DYN

    INT --> EXP
    ENV --> EXP
    STATE --> EXP
```

**说明：** 图中 `CFG --> PLOAD` 是唯一允许的文件读取路径（规则 A7）；
`PLOAD -.->` 是**数据**流（参数对象注入），不是 import 依赖。
`core/params` 是叶子模块，不 import 图中任何其他模块（规则 A8）。

---

## 5. 数据流 (Data Flow)

### 5.1 单步闭环数据流

```
                      ┌──────────── 状态估计接口 (Phase 5) ────────────┐
                      │                                                │
  p_ref, ψ_ref        ▼                                                │
      │        ┌──────────────┐  q_ref        ┌──────────────┐         │
      └───────▶│ position 环  │──────────────▶│ attitude 环  │         │
               │  (最外环)     │               │              │         │
               └──────┬───────┘               └──────┬───────┘         │
                      │ T_cmd (总推力)                 │ ω_ref            │
                      │                              ▼                 │
                      │                     ┌──────────────────┐       │
                      │                     │   rate 环        │       │
                      │                     │   (最内环)        │       │
                      │                     └────────┬─────────┘       │
                      │                              │ τ_cmd           │
                      ▼                              ▼                 │
               ┌─────────────────────────────────────────────┐         │
               │  core/mixer : 控制分配                       │         │
               │  (T_cmd, τ_cmd, geometry, kT, kQ) → commands │         │
               └────────────────────┬────────────────────────┘         │
                                    │ per-rotor command / ω            │
                                    ▼                                  │
               ┌─────────────────────────────────────────────┐         │
               │  core/motor : 电机 + 桨模型                  │         │
               │  → T_i, Q_i（准静态，无滞后：A-06）            │         │
               └────────────────────┬────────────────────────┘         │
                                    │ T_total, τ_body                  │
                                    ▼                                  │
               ┌─────────────────────────────────────────────┐         │
               │  core/dynamics : 刚体动力学                   │         │
               │  ẋ = f(x, T_total, τ_body, F_dist, τ_dist)  │         │
               │  + simulation/environment 的重力/风扰动       │         │
               └────────────────────┬────────────────────────┘         │
                                    │ ẋ                                │
                                    ▼                                  │
               ┌─────────────────────────────────────────────┐         │
               │  simulation/integrator : 时间推进             │         │
               │  x_{k+1} = step(f, x_k, dt)                 │         │
               └────────────────────┬────────────────────────┘         │
                                    │ x_{k+1}                          │
                                    ▼                                  │
               ┌─────────────────────────────────────────────┐         │
               │  core/state : 归一化 · 校验 · 派生量           │─────────┘
               │  (四元数归一、欧拉角派生、body/world 变换)      │  反馈
               └─────────────────────────────────────────────┘
```

### 5.2 数据流关键约定

| 编号 | 约定 |
|---|---|
| F1 | 控制器的**唯一输入**是参考量与状态（或其估计）；不得读取仿真器内部量（如"真实风场"） |
| F2 | 控制器输出的是**抽象指令**（力矩 / 推力 / 转速），旋翼级指令只能由 `mixer` 产生 |
| F3 | `dynamics` 的输入必须是**物理量**（N, N·m），不接受归一化油门 |
| F4 | 扰动力/力矩由 `environment` 生成，作为 `dynamics` 的附加输入，**不**混入控制输出 |
| F5 | 每个采样步记录：时间、状态、参考、控制输出、饱和标志——这是所有指标计算的数据来源 |
| F6 | 四元数再归一化**实现**于 `core/state`（唯一定义处）；由积分器按 `simulation_params.yaml: renormalise_quaternion` 每步调用，**禁止**各模块各自实现 |
| F7 | 参数只能来自 `core/params` 的装载结果，且**只读**（规则 A7、契约 C2） |

### 5.3 一次实验的数据流

```
实验配置(场景 + 参数集)  →  闭环仿真时间序列  →  指标计算  →  results/ 产物
        ▲                          ▲                              │
        └──── 参数哈希 / 代码版本 ───┴────────────── 实验记录 ◀──────┘
```

---

## 6. 接口契约

### 6.1 状态向量 —— **已冻结（Phase 1）**

`docs/theory/state_definition.md` 已把核心状态冻结为 **13 维**：

| 分量 | 含义 | 维数 | 单位 | 坐标系 |
|---|---|---|---|---|
| `p` | 位置 | 3 | m | World ENU |
| `v` | 线速度 | 3 | m/s | World ENU |
| `q_wb` | 姿态四元数 `[w,x,y,z]` | 4 | — | body → world |
| `ω_b` | 机体角速度 | 3 | rad/s | Body FLU |

* **旋翼转速不进入状态**（CF-5）⇒ 电机模型必须是准静态的（`assumption.md` A-06 / A-09）。
* 欧拉角、`v_b`、`ω_w`、高度 `h = p_z` 均为**派生量**，不重复存储。
* 状态位于流形 `ℝ³×ℝ³×S³×ℝ³`（`dim = 12`）而嵌入 `ℝ¹³`，故每步必须再归一化 `q`。

### 6.2 函数签名草案（**仍未冻结**）

> ⚠️ 与 §6.1 不同，以下签名**尚未**由负责人冻结；Phase 2 开始时确认或修改。
> 参数装载接口的签名**已经冻结**，见 `core/params/README.md`。

```python
# core/dynamics
def state_derivative(state, params, total_thrust_N, torque_body_Nm,
                     force_dist_world_N, torque_dist_body_Nm) -> StateDerivative

# core/motor
def rotor_forces(omega_radps, params) -> tuple[thrust_N, torque_Nm]

# core/mixer
def allocate(total_thrust_N, torque_body_Nm, params) -> rotor_commands

# simulation/integrator
def step(f, state, dt, **kwargs) -> next_state
```

* 一律**显式传入** `params`，不使用全局配置（规则 A6/A7）。
* 一律使用**关键字参数**传递带单位的量，避免位置参数写错顺序。

### 6.3 状态估计接口（Phase 5 目标）

`core/state/` 暴露一个**估计器协议**（输入测量、输出状态估计）；
`estimation.estimator` 为 `null` 时使用"理想状态直通"实现。
**在假设 A-12 成立期间，所有实验结论必须显式声明使用了理想状态反馈。**

---

## 7. 数值策略 (Numerical Strategy)

| 项目 | 约定 |
|---|---|
| 浮点类型 | `float64`（禁止默认 `float32` 累积误差） |
| 单位 | SI，角度弧度 |
| 积分器 | **定步长 RK4**（O-2 已解决）；具体参数在 `configs/simulation_params.yaml`，**不得**写在代码里 |
| 步长 | 由 `simulation_params.yaml` 指定，**不得**写在动力学代码里 |
| 四元数归一化 | 每步后归一化，并记录归一化前模长以监控数值漂移 |
| 奇异性 | 核心不使用欧拉角 |
| 随机性 | 所有随机源必须显式传入种子；禁止使用全局随机状态 |
| 时间 | 仿真时间由步数 × 步长决定，**禁止**使用墙钟时间影响结果 |

---

## 8. 阶段路线图 (Phased Roadmap)

> Phase 1 重新定义了阶段划分：Phase 0 原计划中的"Phase 1 = 物理内核"已作废。
> **下表中 Phase 2 及以后为建议排期，待负责人确认。**

| Phase | 名称 | 交付物 | 状态 |
|---|---|---|---|
| **0** | Architecture Initialization | 目录结构、坐标冻结、参数规范、架构与验证计划、README、首次 commit | ✅ 完成（`1b78665`） |
| **1** | **Mathematical Foundation Freeze（当前）** | `docs/theory/` 六份冻结文档；`core/params/` 接口设计；`configs/simulation_params.yaml`；`pyproject.toml` | ✅ 本阶段交付 |
| **2** | Core Dynamics Implementation | `core/params` 实现（V1–V14）、`core/state`（13 维状态 + 姿态代数）、`core/dynamics`（刚体状态方程）、`core/motor`（电机/桨模型）、`core/mixer`（SA-3 分配）+ 测试体系 | ✅ 已交付 |
| **2.5** | Open-source Architecture Study | `docs/reference_projects/` 四份对比分析（PX4 / Crazyflie / gym-pybullet-drones + 综合参考），钉住各项目 commit；四项裁决 D-032 | ✅ 已交付 |
| **2.6** | Baseline Physical Configuration Freeze | `docs/reference/baseline_vehicle.md` 基准参数表 + 全推导 + 复现哈希；`quad_params.yaml` 基准值冻结（CF-15 / D-031）；`tests/unit/test_baseline_config.py` 把推导与标注变为可执行约束 | ✅ 已交付 |
| **3A** | **Attitude Control Interface Design** | `docs/control/attitude_control_interface.md`（仅接口：输入/输出/分配接口/anti-windup/参数归属）；`docs/control/phase3_decisions.md`；五项裁决 D-033…D-037 | ✅ 已交付（审核通过） |
| **3B-1** | **Rate Controller Mathematical Design** | `docs/control/rate_controller_design.md`（仅数学：误差/控制律/前馈/anti-windup/参数结构/饱和积分处理/单位坐标）；`docs/control/phase3b1_decisions.md`；三项裁决 D-038…D-040 | ✅ 已交付（审核通过） |
| **3B-2** | **Attitude Controller Mathematical Design** | `docs/control/attitude_controller_design.md`（仅数学：误差四元数/最短路径/符号约定/控制律/attitude→rate 接口/与速率环关系/参数结构；**无积分**，D-036）；`docs/control/phase3b2_decisions.md`；四项裁决 D-041…D-044；Phase 3A 接口文档修订至 `1.1.0`（删除 `w_ff`，D-042） | ✅ 已交付（审核通过） |
| **3B-3a** | **Control Parameter System Migration** | `control` 组类型化（`RateControlParams`/`AttitudeControlParams`/`ControlLimits`）· `quad_params.yaml` schema **2.3.0** + 基准控制值（19 键，CH/DV 可复算）· `ParamLoader` 新校验 CL-4/CL-5 + 未知键拒绝 · `tests/unit/test_control_params.py` · `docs/control/phase3b3a_decisions.md`；裁决 D-045…D-051 | ✅ 已交付（审核通过） |
| **3B-3b-0** | **Controller Implementation Study** | `docs/reference_projects/controller_implementation_reference.md`（PX4/Crazyflie/Betaflight/ArduPilot 的实现层对照，证据分【P】/【S】/【G】三级） | ✅ 已交付 |
| **3B-3b-1** | **Rate Controller Implementation** | `controllers/`（`reference.py` + `rate/`：`RateController`、`RateControlStatus`、开关/饱和枚举）· `tests/unit/test_rate_controller.py`（43 项，R1-V-01…13）· `docs/control/phase3b3b1_decisions.md`（CL-6…CL-10） | ✅ 已交付（待审核） |
| **3B-3b-2** | **Attitude Controller Implementation** | `controllers/attitude/`（`AttitudeController` · `AttitudeControlStatus` · 四元数原语）· `controllers/reference.py` 新增 **`AttitudeReference`**（输入对象，AT-I4）· `tests/unit/test_attitude_controller.py`（59 项，R2-V-01…13）· `docs/control/phase3b3b2_decisions.md`（CL-11…CL-15）；AT-10 已更正（文档 `1.2.0`） | ✅ 已交付（审核通过） |
| **3B-3b-3** | **Controller Pipeline Boundary** | `controllers/pipeline.py`（**编排层**：顺序 / 生命周期 / `dt` 校验 / 状态读取 / 命令连接 / 反馈回流；**不含控制律**）· `tests/unit/test_controller_pipeline.py`（39 项）· `docs/control/phase3b3b3_decisions.md`；裁决 **D-052** | ✅ 已交付（审核通过） |
| **3B-3c** | **Minimal Closed-Loop Verification** | `experiments/closed_loop_verification.py`（验证入口 + 逐周期记录；本地 RK4 仅用于推进时间）· `tests/physics/test_closed_loop_attitude.py`（**20 项解析验证**）· `docs/control/phase3b3c_decisions.md`；裁决 **D-053** | ✅ 已交付（待审核） |
| 4 | Altitude & Position Control | `controllers/position`（含高度环，CF-7） | 计划（未开始） |
| 5 | State Estimation Interface | 估计器协议 + 理想/滤波实现 | 建议 |
| 6 | Verification & Experiments | `simulation/integrator`、`experiments/` 场景、`tests/regression/` 基线、指标与图表 | 建议 |

> **Phase 1 明确不做：** 动力学代码、控制器代码、PID、仿真代码、YAML 解析与参数校验
> 实现。本阶段唯一新增的 Python 代码是 `core/params/` 的**接口骨架**，
> 其全部公开调用均抛出 `NotImplementedError`。

> **Phase 2 明确不做（范围边界）：** PID、姿态控制、位置控制、高度控制、
> `simulation/integrator`、`experiments/`。本阶段交付**物理内核**：参数 → 状态 →
> 动力学 → 电机 → 分配。控制层与仿真运行层在该链路两端的接口已冻结
> （`allocate` 的联合返回类型、`rotor_forces` 以 `n` 为输入），但实现留待 Phase 3+。
>
> **Phase 2.5 / 2.6 明确不做：** Phase 2.5 只做**架构阅读与对比**（未引入依赖、未 vendor
> 源码、未改 `core/`）；Phase 2.6 只做**配置冻结与文档**（未实现任何控制器、未改动
> `core/` 任何代码、未修改 `schema_version`）。
> 两者都**不**触碰 `controllers/`、`simulation/`、`experiments/`。
>
> **Phase 3A 明确不做：** 只做**接口设计**。交付物是两份文档
> （`docs/control/attitude_control_interface.md`、`docs/control/phase3_decisions.md`）。
> **未实现任何控制算法**（无 PID、无控制律、无 anti-windup 实现）、**未做任何仿真实验**、
> `controllers/**/*.py` 文件数保持 **0**、`core/` 与 `configs/*.yaml` **零改动**
> （`control.*` 结构冻结但**保持 `null`**，填值属 Phase 3B，见 D-037）。
>
> **Phase 3B-1 明确不做：** 只做**数学设计**。交付物是
> `docs/control/rate_controller_design.md`（冻结 7 项：误差定义 / 控制律 / 前馈接口 /
> `AllocationFeedback` 与 anti-windup 关系 / 参数结构 / 饱和下积分处理 / 单位与坐标系）
> 与 `docs/control/phase3b1_decisions.md`（D-038…D-040）。
> **未实现 PID、未写 Python、未做仿真实验**；`core/`、`configs/*.yaml` **零改动**，
> 本次改动仅为新增该设计文档与本文档（§8 路线图）的状态同步。
>
> **Phase 3B-2 明确不做：** 只做**数学设计**。交付物是
> `docs/control/attitude_controller_design.md`（冻结 7 项：误差四元数 / shortest path /
> 四元数符号约定 / 姿态控制律 / attitude→rate reference 接口 / 与速率环接口关系 / 参数结构）。
> **未写 Python、未实现 PID、未做仿真实验**；`controllers/**/*.py` 仍为 **0**。
>
> **Phase 3B-3a 明确不做：** 只做**参数体系**。交付物是类型化的 `control` 组、
> `quad_params.yaml` schema **2.3.0** 与基准控制值、`ParamLoader` 的新校验（CL-4/CL-5）
> 与未知键拒绝、`tests/unit/test_control_params.py`，以及
> `docs/control/phase3b3a_decisions.md`（D-045…D-047）。
> **仍未写控制器**（`controllers/**/*.py` = 0，`simulation/**`、`experiments/**` 同为 0）、
> 未改 `core/{state,dynamics,motor,mixer}`、未改 `configs/simulation_params.yaml`、
> 未改 `docs/theory/**` 的任何冻结数学公式、未引入任何新依赖。
>
> **Phase 3B-3b-0 明确不做：** 只做**调研**。交付物是一份对照分析文档，
> **不含任何代码**，且如实标注了证据等级与本次环境的采集限制。
>
> **Phase 3B-3b-1 明确不做：** 只实现**速率环**。交付物是 `controllers/` 包
> （输入契约 + `RateController`）与 `tests/unit/test_rate_controller.py`。
> **未实现姿态环**（属 3B-3b-2）、**未改** `core/**`、`configs/**`、`simulation/**`、
> `experiments/**`、**未新增依赖**。实现过程中发现的两处真实缺陷（积分时序、
> 状态查询残留）已在 `docs/control/phase3b3b1_decisions.md` §4 记录并修复。
>
> **Phase 3B-3b-2 明确不做：** 只实现**姿态环**。交付物是 `controllers/attitude/` 与
> `AttitudeReference`（输入对象）以及 `tests/unit/test_attitude_controller.py`。
> **未实现位置/高度环**（Phase 4）、**未做闭环仿真**（Phase 6）、**未改** `core/**`、
> `configs/**`、`mixer`、`simulation/**`、`experiments/**`、**未新增依赖**。
> 实现澄清 CL-11…CL-15 见 `docs/control/phase3b3b2_decisions.md`，
> 其中 **CL-11 记录了设计文档 AT-10 一句"矩阵等价形式"的笔误**
> （该式退化为 `2·w·v`，在 180° 姿态误差处归零）——实现坚持 AT-E3 的
> `2·vec(q_e)` 约定，并用 90°/180° 两点把它钉死。

---

## 9. 决策记录 (ADR Log)

| ID | 决策 | 状态 | 依据 |
|---|---|---|---|
| D-001 | World = ENU，Body = FLU，右手系 | FROZEN | 与 ROS REP-103 对齐；`z` 向上更符合直觉 |
| D-002 | 四元数 Hamilton 约定、`[w,x,y,z]` 标量优先、`q_wb` 为 body→world | FROZEN | 避免与 JPL/FRD 约定混淆；显式方向后缀 |
| D-003 | 欧拉角 ZYX 内旋，仅作派生输出 | FROZEN | 规避万向节锁定 |
| D-004 | 全平台 SI + 弧度，单位写入键名后缀 | FROZEN | 消除单位歧义 |
| D-005 | 单一参数源 + 禁止硬编码 + `null` 即报错 | FROZEN | 可复现性 |
| D-006 | 数学优先 → 测试优先 → 实现（模块级顺序） | FROZEN | 验证驱动开发 |
| D-007 | 参数由入口注入，模块不自行读配置 | FROZEN | 测试可注入、依赖单向 |
| D-008 | 目录结构严格遵循 Phase 0 任务书，不自行增删 | FROZEN | 负责人指令 |
| D-009 | Phase 0 不含任何可执行代码，空目录用 `.gitkeep` 占位 | FROZEN | Git 不跟踪空目录，且不引入未确认设计 |
| D-010 | 参数装载器落盘于 `core/params/`，且为**唯一允许读文件的叶子模块** | FROZEN (Phase 1) | 负责人指令；规则 A7/A8 |
| D-011 | **数值方法参数分文件** `configs/simulation_params.yaml`；控制增益仍留在物理参数文件的 `control:` 分组 | FROZEN (Phase 1) | 负责人指令；避免"模型变了"与"求解器变了"混淆 |
| D-012 | **高度控制归 `controllers/position`**，不新增 `controllers/altitude` | FROZEN (Phase 1) | 负责人指令（CF-7） |
| D-013 | 机架布局冻结为 **X**；编号 `0=FR,1=FL,2=RL,3=RR`（x→y 逆时针）；`spin = [-1,+1,-1,+1]` | FROZEN (Phase 1) | 负责人指令（CF-1…CF-3）；推导见 `docs/theory/mixer_model.md` |
| D-014 | 核心状态冻结为 **13 维 `[p, v, q_wb, ω_b]`**，**不含**旋翼转速 | FROZEN (Phase 1) | 负责人指令（CF-5）；连带要求电机准静态（A-06） |
| D-015 | 旋翼位置改为**派生量**，从 `quad_params.yaml` 移除 `position_body_m`（schema → 2.1.0） | FROZEN (Phase 1) | 布局冻结后位置完全可推导，同时存储会造成双数据源 |
| D-016 | 引入 `pyproject.toml`（元数据 + 依赖 + pytest/ruff/mypy 配置） | FROZEN (Phase 1) | 负责人指令；不含运行期行为，不含 LICENSE（O-9 未定） |
| D-017 | 数学公式的权威来源迁移至 `docs/theory/`；`docs/coordinate_system.md` 降为工程速查摘要 | FROZEN (Phase 1) | 消除"两处都定义坐标"的双来源风险 |
| D-018 | **准静态电机模型**（裁决 AS-1）：`motor.first_order_time_constant_s = 0` 为**硬约束**；核心状态**维持 13 维**，不扩维 | FROZEN (Phase 1 审核) | 审核裁决；`assumption.md` A-06/A-09；校验 **V13** |
| D-019 | **质心与机体系原点重合**（裁决 AS-2）：`com_offset_body_m = [0,0,0]`；Euler 方程按**质心形式**（公式 D-11）使用 | FROZEN (Phase 1 审核) | 审核裁决；`assumption.md` A-02；校验 **V12** |
| D-020 | **执行机构限幅模型**（裁决 AS-3）：转速上下限 + 推力非负 + 不可反转；可行域 `n ∈ [ω_min², ω_max²]⁴` | FROZEN (Phase 1 审核) | 审核裁决；`assumption.md` A-08；公式 X-17 |
| D-021 | 超限处理冻结为 **SA-3 整体缩放**：`α* = min(1, min_{n⁰_i>0} ω_max²/n⁰_i)`，输出 `n = α*·A⁻¹w`；越界必须被**记录** | FROZEN (Phase 1 审核) | 审核裁决；`mixer_model.md` §6.3 |
| D-022 | `core/mixer` 输出 **`n = ω²`**（**不输出** `ω`）；`ω = √n` 延后到 `core/motor` | FROZEN (Phase 1 审核) | 审核裁决；`mixer_model.md` §6.3.4 |
| D-023 | **物理参数与数值参数分文件为冻结架构约束**：键空间不得重叠（SEP-1…SEP-4），由校验 **V14** 强制 | FROZEN (Phase 1 审核) | 审核裁决；`parameter_management.md` §2 |
| D-024 | **执行机构可行性与失败策略（N-8 最终裁决）**：`n_i > ω_max²` 允许 SA-3 整体缩放；`n_i < ω_min²` 若正比例缩放无法修复，则**禁止 clip、禁止静默修改**，**必须返回 `AllocationFailure`** 并记录 `requested_wrench` / `raw_allocation_n0` / `violation_index` / `failure_reason` | FROZEN (Phase 1 审核完成) | 审核裁决；`mixer_model.md` §6.3（算法 + P-1/P-2）与 §6.4（契约） |
| D-025 | **旋翼位置确认为 `frame.arm_length_m` 的派生量**（`r_i = a·[±1,±1,0]`，`a = L/√2`），参数文件不存储位置 | FROZEN (Phase 1 审核完成) | 审核裁决（N-10）；落实并确认 D-015 |
| D-026 | `configs/simulation_params.yaml` 保留 **baseline 标识**（`meta.status: baseline` + `meta.baseline_id`）；baseline 值一经改动必须提升 `baseline_id` | FROZEN (Phase 1 审核完成) | 审核裁决（N-6）；支撑 SEP-3 的双文件哈希可复现要求 |
| D-027 | 物理参数数值（N-1）与 `omega_min/max`（N-9）**不在 Phase 1 确定**，统一留到 **Phase 2 前配置阶段** | FROZEN (Phase 1 审核完成) | 审核裁决；参数文件 `meta.pending_items` 保持 `null` |
| D-028 | **`AllocationFailure` 的上层处置契约（N-11 最终裁决）**：分配器只检测并返回两类结果；控制层**禁止继续积分累积**、**必须保留 anti-windup 接口**、**不允许静默修改控制需求**；实验层必须记录 `timestamp` / `requested_wrench` / `raw allocation` / `failure_reason`；三层共同**禁止自动隐藏失败、自动 clip、自动终止实验** | FROZEN (Phase 1 最终审核) | 审核裁决；`mixer_model.md` §6.5 |
| D-029 | **O-7（产物格式）/ O-9（许可证）/ O-10（CI）不阻塞 Phase 2** | FROZEN (Phase 1 最终审核) | 审核裁决；三者仍在 §10.3 跟踪 |
| D-030 | **Phase 2 实现澄清 CL-1…CL-3 生效**（见 §12） | FROZEN (Phase 2) | 实现中发现的规范歧义，均已显式记录，无静默偏离 |
| D-031 | **基准物理配置冻结（Phase 2.6）**：`quad_params.yaml` 八个必需物理量填入，`meta.status → confirmed`，新增 CF-15。基准标注为 **`simulation baseline`**、**`not physical identification`**——每个值为**设计选择**或**公式推导**，无一为测量值。设计目标精确命中：`omega_hover = 500 rad/s`、`TWR = 4.0`、`rho_TQ = 0.02 m`、`u_hover = 0.5`。**schema_version 不变（2.2.0）**——仅改数值，未改键/单位/语义 | FROZEN (Phase 2.6) | 审核指令；`docs/reference/baseline_vehicle.md` |
| D-032 | Phase 2.5 调研的四项裁决：**Q-1** PX4 airmode 仅登记为未来候选（不进入当前实现）；**Q-2** 二阶参考模型参数属 `control` 参数，**不进** `simulation_params.yaml`；**Q-3** 速率环接口接受 `angular_velocity_body_radps` 且**不绑定传感器来源**；**Q-4** `min`/`max`/`unit` 参数元数据**暂不修改冻结 schema** | FROZEN (Phase 2.5 审核) | 审核裁决；`docs/reference_projects/controller_design_reference.md` §7/§10 |
| D-033 | **前馈项归属与位置冻结（Phase 3A 裁决 ①）**：一切控制补偿/前馈项（含陀螺力矩补偿 `−ω_b×(Iω_b)`、参考模型加速度前馈等）**属于 controller 侧**，其位置固定在 **`controller → wrench → mixer`** 链路上——即在控制器内计算并**显式叠加进 `Wrench`**、**在分配之前**。`core/mixer` **禁止**实现任何控制补偿（分配器只做 `w → n` 的逆映射，§6.4 FB-1…FB-4 不变）。前馈必须**可关闭、可观测** | FROZEN (Phase 3A 审核完成) | 审核裁决；`docs/control/attitude_control_interface.md` AC-11、`phase3_decisions.md` P3A-1；收敛 `mixer_model.md` §7 MI-3 |
| D-034 | **anti-windup 接口正式签名冻结（Phase 3A 裁决 ②）**：以 **`AllocationFeedback`** 作为分配器 → 控制器的抗积分饱和接口，**六个字段为最小不可裁剪集合**：`allocation_ok`(bool) / `alpha`(float) / `requested_wrench`(Wrench) / `achieved_wrench`(Wrench\|None) / `failure_reason`(str\|None) / `step_index`(int)。载体为连续量而非仅布尔（采纳 A-01）。语义：`allocation_ok=False` ⇒ **冻结**积分累积（不清零）；`feedback is None` ⇒ 视为**未确认**并冻结累积；`α<1`（`status="scaled"`）⇒ 条件积分；**禁止**墙钟时间；**禁止**用固定积分限幅代替饱和感知机制。本裁决**闭合** `mixer_model.md` MI-8 与 §10.3 的 **N-12** | FROZEN (Phase 3A 审核完成) | 审核裁决；`docs/control/attitude_control_interface.md` §6（AC-17…AC-22）、`phase3_decisions.md` P3A-2；落实 D-028 / AS-5（公式 X-25 语义超集） |
| D-035 | **控制周期由 `control_rate_hz` 派生（Phase 3A 裁决 ③ / 关闭 P3A-O-2）**：**不**在 `simulation_params.yaml` 新增任何 `control` 子步参数；`dt_control_s = 1 / control_rate_hz` 为**派生量**，**不存储**（§6 派生量纪律）。控制器**不**自行读取该文件，只接收显式 `dt_control_s` 入参（规则 A7）；控制量在一个控制周期内零阶保持，由驱动层在 `dt_physics_s` 子步上重复下发。**该裁决为纯澄清，不改动 `simulation_params.yaml` 的任何值 ⇒ `schema_version 1.0.0` 与 `baseline_id "sim-baseline-1"` 均不变**（N-6 / D-026 的 bump 条件未被触发） | FROZEN (Phase 3A 审核完成) | 审核裁决；`docs/control/attitude_control_interface.md` §7（AC-23/AC-24）、`phase3_decisions.md` P3A-3 |
| D-036 | **姿态环无积分（Phase 3A 裁决 ④ / 关闭 P3A-O-6）**：`controllers/attitude` **不使用积分项**——采用**无积分姿态环**（PD + 参考模型，结构选型属 Phase 3B）。**积分相关补偿仅允许在 `controllers/rate` 设计**。直接后果：**anti-windup（D-034）只需在速率环实现**，`AllocationFeedback` **无需**路由到姿态环，S-37 的验证面最小（姿态环仍须持有并暴露自身内部状态以供 A-03/S-37 观测）。该裁决**取代** `attitude_control_interface.md` AC-16 中"姿态环可持有累积状态"的备选分支 | FROZEN (Phase 3A 审核完成) | 审核裁决；`docs/control/attitude_control_interface.md` AC-16/AC-19、`phase3_decisions.md` P3A-4；与 D-028 兼容（禁积分累积的约束现仅落在速率环） |
| D-037 | **`control` 参数结构冻结、数值保持 `null`（Phase 3A 裁决 ⑤ / 关闭 P3A-O-4）**：`quad_params.yaml` 的 `control` 分组**结构冻结**为 `rate` / `attitude` / `altitude` / `position` / `limits{max_tilt_rad, max_thrust_N}`（= `core/params/schema.py` 的 `ControlParams` 现行形状，**不新增键、不改名**），归属判据见 `attitude_control_interface.md` §9（AC-35…AC-39，含"带频率量纲的 `ω_n` 仍属 control"，落实 D-032 Q-2）。**数值保持 `null`**：按 V1（`null` 为硬错误）装载器会**正确拒绝**闭环运行，这是**有意的阻塞**；填值与 schema 提升属 **Phase 3B**（控制器设计之后）。**本裁决不改动任何 YAML** | FROZEN (Phase 3A 审核完成) | 审核裁决；`docs/control/attitude_control_interface.md` §9/§13、`phase3_decisions.md` P3A-5；`configs/quad_params.yaml` `meta.pending_items` 保持现状 |
| D-038 | **惯量矩阵依赖注入（Phase 3B-1 裁决 ① / 关闭 P3B1-O-1）**：速率环所需的**惯量矩阵 `I`（Body FLU, kg·m²）由调用方/入口/测试夹具注入**。**控制层不读取配置文件**（`controllers/**` 不得有任何文件 I/O 或 YAML 解析）；**控制层不依赖 `ParamLoader`**（不得 `import core.params` 的装载入口，也不得持有 `QuadParams` 以"需要时再取参数"）。公式 RC-U2 的组合（含惯性积负号）**不得**在 `controllers/**` 内二次实现 ⇒ 单一组合点。控制器**不 import `core/dynamics`**（架构图依赖为 `STATE → 控制层`）；惯量以**数据**注入而非以**模块**依赖流入 | FROZEN (Phase 3B-1 审核完成) | 审核裁决；`docs/control/rate_controller_design.md` §4.1（RC-U3）/§7.2（RC-P1/RC-P2）、`phase3b1_decisions.md` P3B1-1；强化 `architecture.md` 规则 A4/A6/A7 |
| D-039 | **前馈开关归属 `control.rate`（Phase 3B-1 裁决 ② / 关闭 P3B1-O-5）**：前馈开关属 **`control.rate`** 分组；**两个相互独立的开关**，键名冻结为 **`control.rate.enable_rate_ff`**（速率前馈：`omega_ref_body_radps` 参与误差构造）与 **`control.rate.enable_gyro_ff`**（陀螺前馈：`ω_b × (I ω_b)` 加性进入 `τ_cmd`）。任一为 `false` 时另一开关行为不受影响；关闭某通道后输出必须与"从未实现该通道"的版本**逐分量相等**（R1-V-09）。**注意**：`enable_rate_ff` 关的是**速率**前馈，**不是**角加速度前馈（`alpha_ref_body_radps2` 本次**未设开关**，缺失时按 RC-FF3 取显式零；如需 `enable_alpha_ff` 属新增键，见 `P3B1-O-9`） | FROZEN (Phase 3B-1 审核完成) | 审核裁决；`docs/control/rate_controller_design.md` §5（RC-FF1/RC-FF2）、`phase3b1_decisions.md` P3B1-2；落实 D-033"前馈可关闭、可观测" |
| D-040 | **速率环三轴独立控制参数（Phase 3B-1 裁决 ③ / 关闭 P3B1-O-6）**：`Kp` / `Ki` / `Kd` **全部三轴独立配置**，键名冻结为 `control.rate.kp_{roll,pitch,yaw}`（1/s）、`ki_{roll,pitch,yaw}`（1/s²）、`kd_{roll,pitch,yaw}`（无量纲）；**取消**原提议的 `kp_body_radps`（共用）+ `kp_yaw_scale`（偏航缩放）**两键方案，不采用共享缩放**。轴序冻结 `x`→roll、`y`→pitch、`z`→yaw。X 布局对称性（`Ixx = Iyy`，CF-1/CF-13）**不再由参数结构强制**，改由验证条目 `R1-V-04` 断言滚转/俯仰通道数值相同——**参数值不相等即为配置错误**。`integral_limit_body_rad` / `u_max_body_radps2` / `torque_limit_body_Nm` 保持逐向量共用（它们按分量逐项施加，不属"增益共享缩放"）。**仍禁止满 3×3 增益矩阵**（RC-U14）。`control.rate` 冻结键集合共 **14 键**（见 `phase3b1_decisions.md` §4.2） | FROZEN (Phase 3B-1 审核完成) | 审核裁决；`docs/control/rate_controller_design.md` §4.5（RC-U12'）/§7.1、`phase3b1_decisions.md` P3B1-3；细化 D-037 的**组内键**，未改动分组结构 |
| D-041 | **`AttitudeCommand` 正式定义（Phase 3B-2 裁决 ① / 关闭 P3B2-O-1）**：姿态环输出对象正式冻结为 **`AttitudeCommand{ omega_ref_body_radps : ℝ³ (rad/s, Body FLU, 必需), alpha_ref_body_radps2 : ℝ³ (rad/s², Body FLU, 可选, 缺失为显式零) }`**——即**角速度参考 + 角加速度前馈**，**不含任何 `Wrench` 字段**。`omega_ref` 为速率环 FF-1 通道的载体（`enable_rate_ff`），`alpha_ref` 为 FF-2 通道的载体；陀螺前馈仍只在速率环产生（D-039）。与 D-033（前馈在 controller 侧）、D-036（姿态环无积分）、D-038（配置注入）、D-040（三轴独立口径）**均一致，未触动任何前序裁决** | FROZEN (Phase 3B-2 审核完成) | 审核裁决；`docs/control/attitude_controller_design.md` §7（AT-I1/AT-32）、`phase3b2_decisions.md` P3B2-1 |
| D-042 | **Phase 3A 文档修订：删除 `w_ff: Wrench`（Phase 3B-2 裁决 ②）**：修订 `docs/control/attitude_control_interface.md`（FROZEN `1.0.0` → **`1.1.0`**）：① **新增 AC-9b**（`AttitudeCommand` 两字段定义，D-041）；② **删除**旧表述"姿态环可以直接产出前馈 `w_ff`（`Wrench`，例如悬停推力前馈 `m·g`）"，改为"`Wrench` 的产生链固定为 `controller → wrench → mixer`；姿态环只输出角速度参考与角加速度前馈"（AC-10 第 3 条）；③ AC-11 增加"两层前馈分工"说明（速率环陀螺前馈 / 姿态环角加速度前馈）。**`controller → wrench → mixer` 架构约束原样保留**；AC-7（误差四元数定义）逐字不变；AC-12…AC-22、AC-35…AC-39 判据不变。**这是本项目首次修订既有冻结文档**，修订纪律见 `phase3b2_decisions.md` §3.3（须负责人明文指令、须留痕、须同步 ADR、不得夹带未获指令的改动） | FROZEN (Phase 3B-2 审核完成) | 审核裁决；`docs/control/attitude_control_interface.md`（标题块修订记录 / AC-9b / AC-10 / AC-11）、`phase3b2_decisions.md` P3B2-2 |
| D-043 | **限幅参数归属 `control.attitude`（Phase 3B-2 裁决 ③ / 关闭 P3B2-O-2）**：`max_tilt_rad` **自 `control.limits` 迁入 `control.attitude`**；`max_yaw_rate` 为 **`control.attitude` 新增键**，键名带单位后缀 **`max_yaw_rate_radps`**（`parameter_management.md` §4.1 纪律）。`control.limits` 迁移后仅保留 `max_thrust_N`（属外环/分配器域）。**`e_sin_max_xy` 不落盘**：它是 `max_tilt_rad` 的**派生量** `2·sin(max_tilt_rad/2)`，由控制器在**注入配置时**换算（"派生量不存储"纪律）。冻结后 `control.attitude` 共 **5 键**：`kp_att_{roll,pitch,yaw}`（1/s）+ `max_tilt_rad`（rad）+ `max_yaw_rate_radps`（rad/s）。属**组内键迁移/新增**，`ControlParams` 分组形状不变（D-037 口径未破） | FROZEN (Phase 3B-2 审核完成) | 审核裁决；`docs/control/attitude_controller_design.md` §9（AT-39）、`phase3b2_decisions.md` P3B2-3 |
| D-044 | **`control` 暂不填数值、schema 暂不升级（Phase 3B-2 裁决 ④）**：`control.*` 全部键（`rate`/`attitude`/`altitude`/`position`/`limits`）**继续为 `null`**；`quad_params.yaml` 的 `meta.schema_version` **保持 `"2.2.0"`**、`meta.status` 保持 `"confirmed"`、`meta.pending_items` 保持现状。**本次不改动任何 YAML**；D-043 的键迁移/新增**只在文档中冻结**。V1（`null` 为硬错误）继续**正确地拒绝**闭环运行——有意的阻塞。**D-044 要求键迁移 + 新增 + 填值 + 版本提升 + ADR 在 Phase 3B-3 一次性完成**（避免两次 `schema_version` 提升；与 `P3B1-O-4` 为同一件事）。Phase 3B-3 的 9 项变更清单见 `phase3b2_decisions.md` §5.3 | FROZEN (Phase 3B-2 审核完成) | 审核裁决；`phase3b2_decisions.md` P3B2-4；维持 D-037（结构）与 N-13 的现状 |
| D-045 | **控制参数体系类型化（Phase 3B-3a 裁决 ①）**：`control` 组由 `Mapping[str, float] \| None` 改为**类型化数据类**——`RateControlParams`（14 键）/ `AttitudeControlParams`（5 键）/ `ControlLimits`（`max_thrust_N`），外加**显式空占位类** `AltitudeControlParams` / `PositionControlParams`（Phase 4 才有字段）。**不允许 `Any`**。两个前馈开关 `enable_rate_ff` / `enable_gyro_ff`（D-039）为**真 `bool`**：YAML 写 `0`/`1`/`"true"` 一律**拒绝**（`ParamValueError`），以保持"前馈关闭"与"增益为零"可区分。各组拥有**冻结键集**：未知键报 `ParamValueError`（不再作为"静默 no-op"加载）。**`control.rate` / `control.attitude` 变为必填**（V1：`null` 即硬错误），因为 Phase 3B-1/3B-2 设计已冻结；`altitude`/`position`/`limits.max_thrust_N` 仍可选（CL-1，Phase 4 才设计）。**V1 未被放宽**——只按"设计是否已冻结"重划必填范围。新增实现澄清 **CL-4**（`kp`/`ki` 为频率须严格为正；零增益静默关环 ⇒ 拒绝；`kd` 非负）与 **CL-5**（`max_tilt_rad ∈ (0, π/2]`、`max_yaw_rate_radps > 0` 等，用于捕捉单位错误） | FROZEN (Phase 3B-3a 审核完成) | 审核裁决；`core/params/schema.py`、`core/params/loader.py`、`docs/control/phase3b3a_decisions.md` P3B3A-1；细化 D-037 的组内类型，未改动分组形状 |
| D-046 | **`max_tilt_rad` 迁入 `control.attitude`（Phase 3B-3a 裁决 ②；落地 D-043）**：`control.attitude` 现含 `max_tilt_rad`（rad，**自 `control.limits` 迁入**）与新增 `max_yaw_rate_radps`（rad/s，键名带单位后缀，遵守 `parameter_management.md` §4.1）；`control.limits` 仅保留 `max_thrust_N`（Phase 4 填值）。**`control.limits.max_tilt_rad` 被删除而非保留副本**：残留副本触发 `ParamConsistencyError` 并给出迁移指引——一个物理限幅只能有一个家（§6 禁双数据源）。派生量 `e_sin_max_xy = 2·sin(max_tilt_rad/2)`（AT-C4a）**不落盘**，由控制器在注入配置时换算 | FROZEN (Phase 3B-3a 审核完成) | 审核裁决；`tests/unit/test_control_params.py`（残留副本 / 未知键 / 派生量不落盘三类断言）、`phase3b3a_decisions.md` P3B3A-2 |
| D-047 | **`quad_params.yaml` schema `2.2.0` → `2.3.0`（Phase 3B-3a 裁决 ③）**：本次改动含**删除键**（`control.limits.max_tilt_rad`）、**新增 19 个控制键**、**可选性收紧**（`rate`/`attitude` 变必填）、**类型化**（映射→数据类），四项均为**破坏性**变更 ⇒ 按 `parameter_management.md` §4.2/§8 **必须提升版本并新增 ADR**。选 `minor` 位（`2.3.0`）而非 `major`：顶层分组集合未变，与既有的 `2.1.0`（删键）/`2.2.0`（增键）先例同类。**`simulation_params.yaml` 零改动** ⇒ 按 N-6/D-026 **不 bump** `baseline_id`、不升其版本、且不得为其新增键（D-035）。**物理量一个数值都未改动**，故 `tests/physics/` 结论不受影响；但文件哈希变化，已同步 `docs/reference/baseline_vehicle.md` §4（并保留哈希历史）：`quad_params.yaml` → `c9ea75d6…64a2ccf` | FROZEN (Phase 3B-3a 审核完成) | 审核裁决；`phase3b3a_decisions.md` §4（含版本判定逐项核对与哈希历史）、`docs/reference/baseline_vehicle.md` §1.6/§2.6/§4 |
| D-048 | **`max_yaw_rate_radps` 键名冻结（Phase 3B-3a 裁决 ④ / 关闭 P3B3A-O-1）**：键名确认为 **`control.attitude.max_yaw_rate_radps`**（**带单位后缀**）。理由：与平台既有的单位后缀纪律一致（`gravity_mps2`、`arm_length_m`、`omega_max_radps`、`command_upper_bound`…，`parameter_management.md` §4.1）。**禁止**改为无单位后缀形式：`max_yaw_rate`、`yaw_rate_limit` 等一律**不允许**。该键名同时受**冻结键集**保护（D-045）：`control.attitude` 的未知键会被装载器拒绝，因此无后缀写法会直接加载失败而非静默生效 | FROZEN (Phase 3B-3a 裁决同步) | 审核裁决；`configs/quad_params.yaml` `control.attitude`、`core/params/schema.py` `AttitudeControlParams`、`phase3b3a_decisions.md` P3B3A-1 |
| D-049 | **`control.limits` 结构冻结（Phase 3B-3a 裁决 ⑤ / 关闭 P3B3A-O-3）**：`control` 分组最终结构为 **`attitude`**（`kp_att_roll` / `kp_att_pitch` / `kp_att_yaw` / `max_tilt_rad` / `max_yaw_rate_radps`）、**`rate`**（`kp_rate_{roll,pitch,yaw}` / `ki_rate_{roll,pitch,yaw}` / `kd_rate_{roll,pitch,yaw}` / `enable_rate_ff` / `enable_gyro_ff`）、**`limits`**（仅 `max_thrust_N`）。**归属判据**：`max_tilt_rad` 是**姿态约束**（由姿态环施加）⇒ 归 `control.attitude`；`max_thrust_N` 是**执行机构能力限制**（总推力通道 + 分配器可行域）⇒ 归 `control.limits`。**不得再次迁移**——两个键各有唯一归属，重复或再迁移属破坏性变更（须走 ADR）。`control.limits` 不再有其他键 | FROZEN (Phase 3B-3a 裁决同步) | 审核裁决；`configs/quad_params.yaml`、`tests/unit/test_control_params.py`（键集与残留副本断言）、`phase3b3a_decisions.md` P3B3A-2 |
| D-050 | **控制增益性质分类冻结（Phase 3B-3a 裁决 ⑥）**：**全部**控制参数——`kp_att_*`、`kp_rate_*`、`ki_rate_*`、`kd_rate_*`、`max_tilt_rad`、`max_yaw_rate_radps`、`integral_limit_body_rad`、`u_max_body_radps2`——一律归类为 **`simulation baseline design choice`（CH）**。**不是 DV**（不是由物理参数推导）。**不是 ST**（不是标准常量）。**明确边界**：某个 CH 可以由**其他 CH**按文档化公式**算出**（例如 `ki_rate = kp_rate²/100`、`integral_limit = kp_rate/5`），但"由选择推出"仍是**选择**，不因此成为 DV——DV 在本项目的定义是"由**物理参数**推导"。**禁止**：编造论文来源、声称是真实飞控的最佳参数、声称是实测辨识结果。文档与配置必须同时带 **`simulation baseline`** 与 **`not physical identification`** 两个标注 | FROZEN (Phase 3B-3a 裁决同步) | 审核裁决；`configs/quad_params.yaml` 控制组表头、`docs/reference/baseline_vehicle.md` §1.6/§2.6、`phase3b3a_decisions.md` §5 |
| D-051 | **级联比例：约束不变，baseline 内移（Phase 3B-3a 裁决 ⑦ / 关闭 P3B3A-O-5）**：**数学约束保持原样**——`kp_att_i ≤ kp_rate_i / 5`（AT-N7，逐轴）**不变**。**但 baseline 数值禁止贴边界**：原 `kp_att_i = kp_rate_i / 5 = 4.0` **作废**，改为 **`kp_att_i = 0.1 · kp_rate_i = 2.0`**（`kp_rate_i = 20.0`）。**理由**：① 保留级联稳定裕量（AT-N7 的边界值不留给"把速率环当一阶环节"这一近似任何余量）；② Phase 4 位置环需要姿态响应余量；③ 避免 baseline 贴理论边界。**性质声明**：这是 **baseline 参数选择**（仍属 CH，D-050），**不是新的数学约束**——约束的边界值仍是 `kp_rate/5`，只是 baseline 取在其内部（比值为 0.2）。**后果**：`ω_att = 2.0 rad/s`，AT-N6 给出 `ζ = ½√(kp_rate/kp_att) = ½√10 ≈ 1.58`（比原 4.0 对应的 1.118 更过阻尼、无超调），姿态环响应变慢、裕量增大 | FROZEN (Phase 3B-3a 裁决同步) | 审核裁决；`configs/quad_params.yaml` `control.attitude`、`tests/unit/test_control_params.py`（比值断言）、`docs/reference/baseline_vehicle.md` §2.6、`phase3b3a_decisions.md` P3B3A-4 |
| D-052 | **控制器编排边界冻结（Phase 3B-3b-3）**：新增 `controllers/pipeline.py`，把 `attitude → rate → wrench → mixer` 的**调用边界**固化为**只做编排、不含控制律**的一层。冻结六项：① **顺序**——姿态环先、速率环后，每周期各调用**恰好一次**（反向不可表达：速率环的参考就是姿态环的输出，AT-38/D-033）；② **step 生命周期**——一次 `step` = 读状态 → 两次环调用 → 返回记录，**不调用 `allocate`**（`Wrench` 就是分配器输入，F2/F3）、不积分、不推进时间、不读时钟、不计算推力，且编排层**不持有需要复位的状态**（故无 `reset()`）；③ **`dt` 传递**——`dt` 的**唯一所有者是注入点**（速率环，D-035），编排层**不选择、不推导、不覆盖**，而是**要求调用方显式给出并校验**（>0、有限、与速率环周期相差 ≤1e-9 相对），不符即 `PipelineStepError` 且不推进计数器——使 `dt_physics_s` 被误传时**不可能悄悄通过**；④ **state 读取**——只读 `attitude_wb` 与 `angular_velocity_body_radps`，不写状态、不转发位置/速度（属外环 Phase 4/估计器 Phase 5）、不由 `ω_b` 反推四元数、不对参考差分；⑤ **`AttitudeCommand` → 速率环**——**对象同一性**直接传递，**禁止适配器**（适配器意味着契约漂移，字段拷贝会让单测全绿而接口已变）；⑥ **`AllocationFeedback` 回流**——**只到速率环**（D-034/AT-36：姿态环无累积可冻结），**原样透传不缓存**，因此 AC-22 的"上一步"语义既不减少也不增加延迟，并把 `step_index` 回显进记录使该延迟在日志中显式可见。**分层归属**：编排一条只向下调用的序列属 **L3**，放在 `controllers/` 而非 `simulation/`（后者会倒置调用方向，A1/A2） | FROZEN (Phase 3B-3b-3 交付) | `controllers/pipeline.py`、`tests/unit/test_controller_pipeline.py`（39 项）、`docs/control/phase3b3b3_decisions.md`（PB-1…PB-6 与端到端双延迟恒等式） |
| D-053 | **最小闭环验证层冻结（Phase 3B-3c）**：新增 `experiments/closed_loop_verification.py`——把 `attitude → rate → wrench → allocate → motor → dynamics → state` 接成可运行的环，**只做编排、记录与验证**，不含控制律、不含新物理。归属 **L5**（规则 A5 允许 `experiments/` 依赖任何层；`simulation/` 在控制层之下，放那里会倒置调用方向 A1/A2）。**四条设计裁决**：① **时间推进**——验证层内**本地**实现定步长 RK4，只评估冻结的状态方程并实现冻结的再归一化策略（S-2），归一化**前**的模长偏差记入 `QuaternionHealth`（M-06 可观测量）；**它不是** `simulation/integrator`，Phase 6 必须独立实现（该边界后由 **D-054** 冻结为 *verification-only*）。② **推力取物理平衡** `T = m·g`，**不用**夹具合成 `kT` 推导（两者不是同一架飞机），否则验证层自身引入错误工作点。③ **矩臂由 `rotor_forces` 的逐旋翼力复合**（`τ_x = Σy_iT_i`、`τ_y = −Σx_iT_i`、`τ_z = Στ_z,i`，D-15/D-16），**不读回** `achieved_wrench`——从实际交付的旋翼力复合才可能暴露"分配器自述与实际不一致"；并有测试证明该复合与冻结混控矩阵第 2/3 行一致。④ **失败不修需求**：分配失败时按 AS-4 取零执行力矩（物理上确实没有转子指令），失败被**记录**且运行**继续**。**可执行证据**：20 项 `tests/physics/` 闭环断言——误差单调衰减、AT-19 符号链、混控↔电机往返（S-42 精神）、四元数健康（M-06/S-41）、**失败步积分逐分量位相等**（RC-AW4 / S-37 ①）、失败不改 `w`（FB-4 / NF-1）、逐位确定性、时间只来自步序号 | FROZEN (Phase 3B-3c 交付) | `experiments/closed_loop_verification.py`、`tests/physics/test_closed_loop_attitude.py`（20 项）、`docs/control/phase3b3c_decisions.md`（VC-1…VC-4 与实测结果表） |
| D-054 | **Phase 3B-3c 裁决同步（关闭 2 项、延期 2 项，并冻结"进入 Phase 4 前不得改动"清单）**：① **`P3B3C-O-1` 关闭**——验证层的 RK4 **仅用于验证**（*verification-only*）：Phase 6 的 `simulation/integrator` **必须独立实现**为可复用纯步进函数并与 `simulation_params.yaml` 全契约对齐，**禁止**把 `experiments/closed_loop_verification.py` 的循环提升为正式积分器（把验证捷径带进产物）。② **`P3B3C-O-3` 关闭**——`ClosedLoopLog.to_rows()` **被接受为 Phase 6 日志基线**，**但不是冻结的最终 schema**：字段集仍可增删，正式 schema 属 Phase 6（O-7 未决），任何变更须走 ADR；已冻结的是它服务的**契约**（D-028 四字段，现含其中三项，`timestamp` 用仿真时间）。③ **`P3B1-O-1` 延期**——惯量**统一组合入口暂不决定**，**保持由验证层注入**（现状不变；验证层继续充当 D-038 所指的"调用方/夹具"），与 `P3B3B3-O-1` 同源。④ **`P3B3C-O-2` 延期至 Phase 6**——饱和 + 分配失败的**工况级**闭环测试（**契约级**已由 20 项物理验证覆盖：S-37 ① 失败步积分逐分量位相等、④ 不隐藏/不 clip/不自动终止）。⑤ **冻结禁止**：在进入 altitude/position（Phase 4）之前，**不得修改** controller、`core/mixer`、`AllocationFeedback` 契约——即 **D-033 / D-034 / D-038 / D-041 / D-052 / D-053 全部保持原样** | FROZEN (Phase 3B-3c 裁决同步) | 审核裁决；`docs/control/phase3b3c_decisions.md`（§6 状态表、VC-2）、`experiments/closed_loop_verification.py`（模块 docstring 与 `to_rows` 的裁决标注）、`docs/architecture.md` §10.8 |
| D-056 | **Phase 4 接口设计（外环：高度 / 位置）**：新增 `docs/control/phase4_interface_design.md`——**只做接口契约**（类型 / 签名 / 时序 / 错误语义 / 退化语义），**不含控制律数学、不含参数数值、不写任何代码**；并**首次显式定义推力输出契约**，消解 RC-8 留下的实质空档（RC-8 规定速率环原样透传 `total_thrust_N`，而"谁产生 `T_cmd`"在接口上一直是空白；Phase 3B 里那个"调用方"是验证层，其 `T = m·g` 是 D-053 ② 的**验证捷径**，不是控制律）。**三个接口对象**：**`PositionReference`**（`position_ref_world_m` 必填 + `velocity_ref_world_mps`/`acceleration_ref_world_mps2` 可选 + `yaw_ref_rad` 必填——偏航是**独立自由度**，不进入位置误差；`(p_ref, ψ_ref)` **正是** SD-1 所记形式）· **`AltitudeReference`**（高度即 World ENU 的 `z`，**高度环与位置环同属 `controllers/position`，不另建包**，F-1/CF-7）· **`OuterLoopCommand{attitude_reference, total_thrust_N}`**（两路信号**必须作为一次原子决策**交付，否则调用方可配错"上一周期的方向 + 这一周期的大小"；**不得**与环间对象 `AttitudeCommand` 合并）。**推力通道契约（P4-T）**：① **归属**——外环是推力通道**唯一所有者**，速率环只透传、姿态环不产生、混控不做控制补偿（D-033/RC-8）；② **力向量桥接**——落实 AC-6 ④ 的"三维力向量 + 偏航角"上游形式：`b_ref_w = R_wb(q_ref_wb)·ẑ_b`、`F_cmd_w = T·b_ref_w`、`T = ‖F_cmd_w‖`，由此**解释 `T` 天然非负**（它是模长），并规定 `‖F_cmd_w‖ = 0` 时方向**未定义**但 `q_ref_wb` **仍须是有效单位四元数**（退化为零推力，**不是**退化为未定义姿态）；**禁止**在接口暴露 `R_wb` 矩阵（姿态表达已冻结为四元数）；③ **饱和**——外环做**指令整形**（消费者是 `control.limits.max_thrust_N`），混控做**可实现性判定**（D-049 已冻结的归属；`max_thrust_N` **不是**混控 clip，FB-1），两者**不得互相替代**，且"外环饱和"与"分配失败"是**两个独立事件**、日志须可区分、外环饱和**必须上报**；④ **`max_thrust_N = null`**——不做幅值饱和并**上报"上界未配置"**（CL-1 延续；**不填值**，且**不构成硬阻塞**，性质不同于 Phase 3B 前 `control.rate = null` 的 V1 硬错误）；⑤ **悬停前馈归属外环**（兑现 D-042 / AC-9b），故外环需要**质量与重力**——**必须注入**，**禁止**读文件或依赖 `ParamLoader`（D-038/A7）。**时序（P4-S）**：外环周期 > 内环 `dt_control_s`（100 Hz，D-035）；外环 `dt` 与 D-035 **同构**（注入点唯一拥有、派生自速率、不落盘、**必须显式声明并校验**，复用 `_check_dt` 的响亮失败风格而非发明新异常族）；冻结**采样保持**语义——内环每个 `dt_control_s` 消费最近一次外环命令，`ControllerPipeline.step` **签名已够用、无需改动**，**禁止**内环用 `dt_control_s` 推算外环参考变化率，**禁止**对参考差分（RC-U10）；两周期不整除时**禁止静默取整**。**分层（P4-B）**：外环 L3 只向下依赖，**不得** import `core/dynamics`/`core/motor`/`core/mixer`，**不消费 `AllocationFeedback`**（D-034/AT-36 的唯一消费者是速率环），**不产生旋翼指令**，**不扩充 `QuadState`**（AC-6 ②：参考是接口参数不是状态）。**错误语义（P4-F）**：`T < 0` / 零范数四元数 / 形状错误 / `dt` 不匹配 = **构造期或边界响亮失败**（`T<0` **禁止**静默 clip 到 0，因本平台无拉力执行机构）；零推力、幅值饱和、`max_thrust_N = null`、混控失败 = **正常退化而非异常**，保证闭环在饱和与零推力下**仍可继续并留痕**；外环**永远不抛运行时异常**。**兼容性核对**：`AttitudeReference` / `AttitudeCommand` / `AllocationFeedback` / `ControllerPipeline.step` / `Wrench` / `QuadState` / `ControlLimits` **均无需改动**（D-052 管道签名已要求 `reference` 与 `total_thrust_N`）。**开放项 `P4-O-1…O-6`**：外环常量注入载体、`position_rate_hz` 落盘位置、外环抗饱和机制（**`AllocationFeedback` 明确不得路由到外环**）、非整除 `dt` 处理、**外环如何与已冻结的 `ControllerPipeline` 组合（新增外层编排 vs 扩展 D-052 为四段——触及已冻结裁决，本轮不裁决，可能需修订 D-052）**、外环 `status()` 形状与饱和标志命名。**未关闭任何既有开放项**（`P3A-O-1` 的 SD-1 文档同步、`P3A-O-3` 的 MI-3 登记均**保持未决**；P4-T-3 新增了一个饱和来源，**扩大**了延期中的 `P3B3C-O-2` 范围）。**本阶段只新增本文档与本节本行** | PROPOSED (Phase 4 接口设计，待裁决) | `docs/control/phase4_interface_design.md`；依据 `attitude_control_interface.md` §3.2 AC-6④、`architecture.md` §3/§5.1/§8、`state_definition.md` SD-1、D-033/D-034/D-035/D-038/D-041/D-042/D-049/D-052/D-053/D-054/D-055 |
| D-055 | **控制基线发布（Phase 3B-3d）**：新增 `docs/control/control_baseline_release.md`，对已冻结的控制侧做**只读汇总**——**不新增控制算法、不修改任何代码、不进入 altitude/position**（本阶段只新增该文档与本节本行）。**五项交付**：① **组件汇总**——`AttitudeController`（外环，无积分 D-036／无 D 项 AT-21，仅 P + 方向保持倾斜限幅 + 逐分量偏航限幅 + 参考前馈，发布 `AttitudeCommand` 而非 `Wrench` D-041）· `RateController`（内环，唯一积分状态 ξ 与唯一 `AllocationFeedback` 消费者 D-034/AT-36，推力原样透传 RC-8，调用顺序 PID→FF→限幅→`I`→陀螺→限幅 RC-U15）· `ControllerPipeline`（L3 编排，先姿态后速率、`dt` 只校验不拥有、反馈只回速率环且不缓存以精确保留 AC-22 一步延迟）· `ClosedLoopVerification`（L5，局部 RK4 仅验证用、`T = m·g`、矩臂由转子力复合、失败记录不修复）。② **公式→代码映射**——按 `文件:行号` 逐条锚定姿态环 E-1…C-6、速率环 R-1…R-12、编排恒等式 P-1…P-5、验证层 V-1…V-6，并**再次显式登记 AT-10 更正**（矩阵形式 `[v]×v ≡ 0` 退化为 `2·q_e,w·q_e,vec`、模长 `sin θ`、180° 归零，**实现保留 `e_att = 2·vec(q_e)`**，CL-11）。③ **已验证/未验证清单**——把"已验证"重新定义为"**在冻结参数集与明确列举的工况下有可执行证据**"，并逐条写明**为什么不能声称**与**承接阶段**：全局渐近稳定性、大角机动、饱和+分配失败工况级、执行机构动力学、离散化稳定性边界、抗饱和恢复行为、惯量组合入口、正式积分器、日志 schema、`regression`（**已声明但 0 项**）、altitude/position、估计器、分配最优性。④ **Phase 4 入口条件**——G-1…G-6 硬性前置 + C-1…C-11 设计约束（外环只产 `total_thrust_N` 与 `AttitudeReference`；不得旁路 `AllocationFeedback`；不得读文件/依赖 `ParamLoader`/import `core.dynamics`；新增益必须注入并经 `core/params` 类型化；命名遵循单位后缀；`max_thrust_N` 离 `null` 须给可行性依据；新控制值默认 CH；不得提升验证层 RK4 为正式积分器 D-054①；不得把 `to_rows()` 当冻结 schema D-054②；不得顺带决定惯量入口 D-054③）。⑤ **ADR 只读一致性扫描**——`docs/architecture.md` §9 共 **54 行 / D-001…D-054**：**无缺号、无重复、严格升序、54/54 行均为 4 列、`决策` 与 `依据` 列无空值、全部以 `FROZEN` 开头**（无 `PROPOSED`/`SUPERSEDED`/`DEPRECATED` 残留）。**扫描排除一处疑似异常**：按字符统计时 D-034（7 个）与 D-045（6 个）看似多列，实为**正确转义的 `\|`**（`Wrench\|None`、`str\|None`、`Mapping[str, float] \| None`），剔除转义后均为标准 4 列，**非表格损坏**。**只报告不修改**：状态列的阶段标注粒度不统一（Phase 1 有四种写法、`审核完成` 与 `裁决同步` 混用），语义均为"已冻结"，留待下次触及 §9 时统一（该事项本轮已**延期**为 `P3B3D-O-1`，转后续文档维护）。**基线可执行状态**：`538 passed`（unit 432／physics 106／regression 0；控制相关 250 项）、`ruff` 干净、`mypy` 40 文件 0 问题 | FROZEN (Phase 3B-3d 基线发布) | `docs/control/control_baseline_release.md`（§1 组件、§2 映射、§3 清单、§4 入口条件、§5 扫描报告、§7 开放项 `P3B3D-O-1…O-5`）；汇总 D-033…D-054，未修改任何被汇总对象。**审核结果（本轮）**：**审核通过——Phase 3B 控制基线冻结**；`control_baseline_release.md` 接受、本行登记有效、`D-001…D-054` 审计结果接受；**关闭 0 项**，**延期 `P3B3D-O-1`**（阶段标注统一转后续文档维护，不阻塞 Phase 4）；保持 controller / mixer / `AllocationFeedback` 不改、不进入 altitude/position；下一阶段**先做 Phase 4 接口设计，不得直接编码** |
| D-057 | **Phase 4-1 外环数学设计（高度环 / 位置环）**：新增 `docs/control/phase4_outer_loop_design.md`——**纯数学设计**，**不写代码、不改 config/schema、不改 D-033…D-056 任一条、不扩展 `ControllerPipeline`**；外环出口**唯一**为 `OuterLoopCommand`，**`AllocationFeedback` 不进入外环**。**核心结构**：几何（无奇异）级联——竖直与水平通道**都先产出加速度量纲**的指令（`a_des,z_w` / `a_des,xy_w`），合并为 `a_des_w`，再由 `F_req_w = m(a_des_w − g_w)`（`g_w = [0,0,−g]ᵀ`，**重力前馈只出现一次**）导出**力向量**，最后一步**同时**给出 `T_cmd = ‖F_req_w‖` 与 `q_ref_wb`。**为什么以加速度为核心中间量**：力向量由**同一个** `a_des_w` 导出，故"推力大小"与"姿态方向"**必然一致**（D-056 的 P4-I-3.3）；若竖直通道直接算推力、水平通道另算倾角，两者会在**不同量纲**上各自饱和，饱和后**不再满足力向量一致性**。**高度环**：`e_z = z_ref − z`（误差一律"参考 − 实际"，与 RC-E1 同向）、`a_des,z_w = a_ref,z + kp_alt·e_z + kd_alt·e_vz + ki_alt·ξ_z`；饱和**上下界非对称**，且 **`a_z,min ≥ −g` 是物理硬约束**（否则 `F_z < 0`，本平台无拉力执行机构 ⇒ 不可表示）。**位置环**：`a_des,xy_w = a_ref,xy + Kp·e_p,xy + Kd·e_v,xy + Ki·ξ_xy`，只作用于 `x_w`/`y_w`（`z` 归竖直通道，**不重复控制**）；饱和为**方向保持的模长缩放**——逐分量 `clip` 会**改变水平合力方向**、在无需求的方向上产生加速度，是**物理上错误**而不仅是精度问题（与姿态环 AT-C4 的"限制时不许悄悄转向"**同一哲学**）。**推力向量生成（倾角约束）**：`F_z = m(a_des,z_w + g)`、`F_h,max = F_z·tan θ_max`、`F_h` 按模长缩放；**顺序承重**——先算 `F_z`（用未修改的 `a_des,z_w`）再导出 `F_h,max` 最后缩放 `F_h`，否则 `tan θ ≤ tan θ_max` **不再成立**。**倾角耦合**：`T_cmd = F_z / cos θ`，即**倾斜飞行自动需要更大推力**以维持同一竖直力；由力向量**直接取模长**即自动得到，**任何额外的 `1/cos θ` 补偿项都会造成双重补偿**。**基线数值校验**（`m = 1.0 kg`、`g = 9.80665 m/s²`、`θ_max = 30°`）：`1/cos θ_max = 1.15470`（最大倾角下推力为竖直力的 115.5%）、`g·tan θ_max = 5.6619 m/s²`（**水平机动能力约 0.577 g，不是 `g·sin θ_max`**）。**`AttitudeReference` 生成**：`b_ref_w = F_req_w/‖F_req_w‖`，用 **Gram–Schmidt 正交化**构造 `R_wb,ref`（第 3 列即推力方向，**不用欧拉角、无万向节锁定**），再转四元数（**分支法**求数值稳定，**禁止** `w = √(1+trace)/2` 单分支；约定 `w ≥ 0` 使参考确定，并**显式留证**该约定在 180° 处会 `±q` 跳变——本平台不受影响因**从未对参考差分**（RC-U10），若将来有人对参考差分则必须先解除该跳变）。**平行退化的确定性规则**：`b_ref_w ≈ +ẑ_w`（悬停/垂直爬升，最常见）取 `y_c = ẑ_w × h_ref_w` 使**偏航精确等于** `ψ_ref`；`b_ref_w ≈ −ẑ_w` 分支**不可达**——由 `F_z ≥ 0` 且 `θ ≤ θ_max = 30° < 90°` 保证 `b_ref_w` 始终在 `+ẑ_w` 的 30° 锥内（**可验证不变量**）。**前馈保守取零**：外环**显式给零向量**（非 `None`，使"确实决定不提供前馈"在日志中可观测），**禁止**对参考差分造角速度；代价是姿态纯比例跟踪有滞后、不产生姿态静差（D-036）但**压低**位置环可达带宽。**饱和责任边界（四层）**：外环（竖直加速度 / 水平加速度 / 推力幅值，**上界来源分立且各自上报**）· 姿态环（AT-C4/AT-C4b，已冻结）· 速率环（RC-U13，已冻结）· 混控（SA-3，已冻结）；**嵌套条件** `θ_max,outer ≤ θ_max,attitude` 必须成立，否则外环会持续要求姿态环做不到的倾角而位置误差无界累积且**无人上报**（外环看不到 `AttitudeSaturationFlag`）——建议**装配期注入**姿态环**已存在**的 `tilt_error_bound`，**不新增同义参数**（避免双数据源）因而**不需修改任何冻结接口**；并列出**六条禁止的错误分工**（外环改 `τ`、外环改 `T_cmd` 迁就姿态、姿态环补偿推力不足、混控改 `T_cmd`（D-033）、速率环改写推力（RC-8）、`max_thrust_N` 替代混控可实现性判定（FB-1））。**抗饱和（由约束 ⑥ 决定）**：条件积分 + **冻结不清零**（与 RC-AW4 同语义）+ 模长投影（数值保护，非抗饱和机制）；**"外环饱和"与"分配失败"是两个独立事件**，日志须可区分。**参数结构建议（不落盘）**：`control.altitude` = `kp_altitude`(1/s²)/`kd_altitude`(1/s)/`ki_altitude`(1/s²)/`a_max_up_mps2`/`a_max_down_mps2`（**必须 ≤ g**）/`integral_limit_altitude_m`；`control.position` = `kp_position_{x,y,z}`(1/s²)/`kd_position_{x,y,z}`(1/s)/`ki_position_{x,y,z}`(1/s²)/`integral_limit_position_m`；全部 **CH**（D-050），命名遵循单位后缀（D-048）；**不新增"水平加速度上界"键**（由 `θ_max` 与当步 `F_z` 导出）；**增益单位是 1/s² 而非频率，与 `kp_rate`(1/s) 量纲不同，故不可照抄 D-051 的"系数×内环"比值惯例**；并冻结**带宽排序** `ω_rate ≳ ω_attitude ≫ ω_position`（级联稳定性的必要条件）。**约束集的三条隐含裁决**（据实标注，待负责人确认）：`P4-O-5` **由约束 ④ 排除"扩展 D-052 为四段"** ⇒ 采用"新增外层编排"、**D-052 无需修订**；`P4-O-3` **由约束 ⑥ 决定**为条件积分 + 本地标志；`P4-O-4` 属编排层、本文不涉及。**新开放项 `P4-1-O-1…O-6`**：外环看不到内层饱和的缺口、`x`/`y` 增益是否相等与 `ψ̇_ref` 前馈、**零推力退化规则（`ε_T`）**、推力饱和后是否协同收缩倾角、平行退化阈值 `ε_p`、**倾角上界的注入方式**。**未关闭任何既有开放项**；本文新增 3 种外环饱和来源，**再次扩大**延期中的 `P3B3C-O-2` 范围 | PROPOSED (Phase 4-1 外环数学设计，待审核) | `docs/control/phase4_outer_loop_design.md`（§2 坐标系、§4 高度环、§5 位置环、§6 推力向量、§7 `AttitudeReference`、§8 饱和边界、§11 参数建议、§14 开放项）；依据 AC-6④、AT-C4/AT-C4b、RC-8、D-036、D-040、D-043、D-048、D-049、D-050、D-051、CF-7、D-056 |
| D-058 | **Phase 4-2 外环控制器数学设计（PositionController / AltitudeController）**：新增 `docs/control/phase4_outer_controller_design.md`——**纯数学设计**，**不写代码、不改 config/schema、不改 D-033…D-057、不扩展 `ControllerPipeline`**；输出**保持** `OuterLoopCommand`，**`AllocationFeedback` 不进入外环**。**架构（承 CF-7）**：高度环与位置环**同属 `controllers/position`**；二者是**共享数学核心的两个入口**——`AltitudeController` = 共享竖直通道 + 合成层（水平恒零），`PositionController` = 共享竖直通道 + 水平通道 + 合成层；**共享块只允许一个实现**（否则两处漂移，破坏 4-1 的"单一路径"），且**二者互斥使用**（同一时刻只能有一个外环在跑，否则两个控制器同时决定 `T_cmd`，违反 `P4-T-1` 的"推力通道唯一所有者"）。**外环状态定义**：严格区分**物理状态**（只读、绝不写）与**控制器状态**（`ξ_z` / `ξ_xy` / 步计数 / 标志快照，仅显式 `reset()` 清理）；`ξ` 单位是 **m·s**（与速率环的 rad **不同量纲**，故 `integral_limit_*` 数值不可互套）；**不持有** `ω̇` 微分估计——外环 `Kd` 作用在**速度误差**上、速度由状态直接给出，**不存在**速率环 RC-U9 那样的差分噪声通路（外环与速率环的一处本质差异）。**时序**：`dt` 构造期**注入**（承 D-035：不落盘、派生自速率、非法即构造期响亮失败），**不从 `dt_control_s` 反推**；八步全序冻结，且 **`ξ(k)` 用、`ξ(k+1)` 存**（与速率环 **CL-6 同一纪律**，颠倒即一步超前并由增量恒等式暴露）；首周期 `ξ(0)=0` 与无积分控制器**完全等价**（**无特例分支**）；`update` 在状态固定时为**纯函数**（不读时钟、不读文件、无随机性）。**积分与饱和**：竖直与水平积分**逐通道独立**（一个通道饱和不得冻结另一个——两者饱和源于不同物理原因：竖直=推力能力、水平=倾角能力）；积分输入是**位置误差**（使 `ki·ξ` 与 `kp·e_p` 同量纲同符号语义）；模长投影为**数值保护而非抗饱和机制**（水平**必须用模长**而非逐分量 `clip`，否则会改变积分方向，与 `P4-PO-3` 方向保持同一理由）；抗饱和选定**条件积分 + 冻结不清零**（与 **RC-AW4 同语义**），并**记录被拒的 `back-calculation` 方案及两条拒绝理由**（`Ki=0` 时退化需分支；会把积分状态变成饱和量的影子并在倾角饱和时跨通道污染），同时**诚实标注冻结机制的已知代价**：饱和期间已累积的 `ξ` 会产生**有界但非零**的恢复窗口；`g_sat` 判据是"指令**是否真的被改动**"（承 AT-C4 只在 `ratio<1` 上报的纪律），**且推力幅值饱和（`P4-FV10`）不冻结竖直积分**（否则"推力不够"会错误抑制"高度修正"）。**零推力退化（判决 `P4-1-O-3`）**：`F_z ≤ ε_F` ⇒ `b_ref_w = ẑ_w`（**保持竖直**）、`T_cmd = 0`、偏航仍由 `ψ_ref` 精确给出、上报退化标志；**三选一记录**：拒绝"保持上次参考"（使参考**历史相关**，破坏纯函数性，且需额外状态与首调用特例）与"取当前姿态"（使参考依赖状态而**掩盖真实姿态偏差**，在零推力段姿态自由漂移而日志误差看起来很小，属 `NF-1` 精神的**静默错误**）；`ε_F` 为**实现常量**（类比 `CL-8` 的 `epsilon_alpha`，**不进 `quad_params.yaml`**），建议域 `1e-9…1e-6 N`；**并轨 `P4-1-O-5`**——不保留独立的平行退化阈值 `ε_p`，只留一个 `ε_F`；并冻结**可测性**要求："**竖直**"与"**退化**"是两件事（悬停 `F_h=0`、`F_z=mg` 使 `b_ref_w=ẑ_w` 但**不得**置退化标志）。**判决 `P4-1-O-6`**：倾角上界**装配期注入**姿态环**已存在**的界，**不新增同义参数**（避免双数据源）；建议注入 `theta_max` 标量本身（若注入 `e_sin_max_xy` 还需 `θ = 2·asin(e/2)` 反解，多一次三角反解与精度损失）；**不需要安全裕度**（取同一数值时外环不会要求姿态环做不到的倾角，由 P4-CP-3 证明）。**一致性证明（`P4-CP-*`）**：① **公式级逐条对应表**（16 行）证明**无一条被改写**，本文只**增加** 4-1 未规定的控制器内部内容；② **两控制器一致**——当 `AltitudeReference` 与 `PositionReference` 的竖直字段逐字段相等且水平参考恒等于当前水平状态时，二者输出**相等**，故高度环**不是**位置环的简化复制而是其在 `e_p,xy ≡ 0 ∧ ξ_xy ≡ 0` 上的**限制**（这正是"共享块唯一实现"的**证明依据**而非风格偏好）；③ **倾角不变量**在饱和路径与退化路径**都保持**，并借此说明 `P4-FV9` 的 `a_z,min ≥ −g` **不可放宽**（若允许 `F_z<0` 则 `θ` 跨 90°、`tan` 变号、不变量随即失效）；④ **竖直指令不受推力幅值饱和影响**——`F_z` 与 `θ` 在 `P4-FV10` 之前确定且不被改写，故能力充足时 `F_z,achieved = F_z` **精确**，4-1 §6.5.3 所担心的"推力饱和掉高度"**只在能力不足工况**出现，故 `P4-1-O-4` **降级**为能力不足工况的取舍策略；⑤ **诚实标注未证边界**（闭环稳定性、抗扰动稳态无差、整链饱和行为、`ε_F` 邻域 Lipschitz 性）——避免把**接口一致性**误读为**稳定性结论**。**参数结构（不落盘）**：细化 4-1 §11.2 并补两项——① `dt` 的**键形态**候选（`position_rate_hz`/`altitude_rate_hz`，属数值侧、不进 `quad_params`），落盘位置仍开放；② **对 `CL-4` 的一处措辞更正主张**：`CL-4` 统一规定 `ki_*` **必须严格为正**，但外环 `ki_* = 0`（关闭积分）应为**合法设计**（纯 PD 外环），且不会使任何机制失效（`g_sat` 仍在，只是积分恒零），与速率环"零增益静默关环即拒绝"**语义不同**；故外环参数校验**须按组单独定义、不得直接继承 `CL-4`**，待 Phase 4-3 确认。**一处接口收紧（标注）**：`AltitudeReference` **须补必填 `yaw_ref_rad`**——4-1 §2.1 未列该字段，但 `OuterLoopCommand` 必须含 `AttitudeReference`（约束 ⑤）而 `q_ref_wb` 需要偏航取向，缺失则只能凭空假定 `ψ_ref = 0`，会把一个参考自由度**静默钉死**；该收紧属 4-1 未覆盖的接口细节，**未修改 4-1 文档**。**新开放项 `P4-2-O-1…O-9`**：外环看不到内层饱和的缺口、水平增益是否分轴与 `ψ̇_ref` 前馈、推力饱和后的协同策略、外环速率参数落盘、两环模式切换、`status()` 形状、是否改用反算、`AltitudeReference` 补偏航字段、外环 `ki=0` 是否允许。**未关闭任何既有非 4-1 开放项**；本文新增条件积分窗口与退化路径两个待测面，**再次扩大**延期中的 `P3B3C-O-2` 范围，并新增 14 条建议验证条目待编号（`P3A-O-5` 同源） | PROPOSED (Phase 4-2 外环控制器数学设计，待审核) | `docs/control/phase4_outer_controller_design.md`（§2 状态、§3 时序、§4 两控制器关系、§5 积分与饱和、§6 零推力、§7 PositionController、§8 AltitudeController、§9 参数建议、§10 一致性证明、§12 开放项）；依据 CF-7、AC-6②④、RC-I5、RC-U9、RC-U10、RC-AW4、CL-6、CL-8、D-035、D-038、D-040、D-048、D-050、D-051、D-056、D-057 |
| D-059 | **Phase 4-3 外环参数体系与装配设计**：新增 `docs/control/phase4_parameter_assembly_design.md`——**设计文档**，**不写 controller 代码、不改 YAML、不进入外环实现**；保持 `OuterLoopCommand`、**不修改 `ControllerPipeline`**、`AllocationFeedback` **不进入外环**、**不修改 Phase 3B 冻结内容**。**定位澄清（重要）**：本阶段产出**参数体系设计**（键 / 单位 / 量纲 / 分类 / 装配 / 校验规则），**不是参数落盘**——落盘须同时改 `core/params/schema.py`（空占位类→类型化类）并提升 `schema_version`，且按 `CL-1`/D-045 先例会让 `control.altitude`/`position` **由可选变必填**（`null` 成硬错误），那是**会立即改变装载器行为**的决定，故**明确指派给 Phase 4-4**；本文给建议值但**全部标注"未落盘"**。**量纲总表（`P4-3-D1`）**：`kp` = **1/s²**（与速率环/姿态环的 1/s **量纲不同**）、`kd` = 1/s、`ki` = 1/s²、`ξ` = **m·s** ⇒ 三者与对应误差相乘**均得 m/s²**，量纲闭合；重申**不可**跨环复用 `integral_limit_*` 数值、**不可**照抄 D-051 的"系数×内环"惯例。**参数结构**：`control.altitude` = `kp_altitude`/`kd_altitude`/(`ki_altitude` 或 `ratio_ki_altitude`)/`a_max_up_mps2`/`ratio_max_down_altitude`/`integral_limit_altitude_m`；`control.position` = `kp_position`/`kd_position`/(`ki_position` 或 `ratio_ki_position`)/`integral_limit_position_m`。**三处"刻意不设键"**：① `max_thrust_N` **不**复制进 `control.altitude`（D-049 已冻结其归属在 `control.limits`，外环只**消费**）；② **无**"最大倾角"键（D-043/D-049 已冻结在 `control.attitude.max_tilt_rad`，外环**注入**）；③ **无**"水平加速度上界"键（由 `θ_max` 与当步 `F_z` **导出**）——三者均为避免双数据源。**`ki` 的两方案（关键裁决项）**：**方案 ①** 显式 `ki_*` 键——直观但与 **`CL-4`**（"`ki_*` **必须严格为正**"）**冲突**，使"纯 PD 外环"（`ki=0`）在 YAML 层**无法表达**，须放宽 `CL-4` ⇒ **触及 Phase 3B 冻结内容**；**方案 ②（推荐）** 只给无量纲 `ratio_ki_*`、由装配层派生 `ki = ratio·kp`——`ki` 成为**派生量而非用户键**，故 `CL-4` 的零增益校验**不适用**，**无需修改任何 Phase 3B 冻结内容**（满足约束 ⑦）即可表达纯 PD；物理依据是"积分极点的**相对**位置（`ki/kp`）才是要设计的东西"，与 D-051 用比值冻结 `kp_att` **同一思路**。**下降侧上界改用比值**：`a_max_down = ratio_max_down_altitude · g`，`ratio ∈ (0, 1]`——由 **`P4-FV9`** 的物理地板 `a ≥ −g` 决定；若用绝对键，用户可填超过物理地板的无效值，该配置**永远不能生效**而成**静默失效参数**（正是 `CL-5` 想防的事）；比值形式使其**结构性不可违反**。**CH/DV/ST 分类**：外环增益与限幅**全部为 CH**（带宽/阻尼/极点位置/裕度都是**选择**），**无 ST**；**一处收窄（显式标注）**：**`max_thrust_N` 的下界是 DV**（≥ `m·g/cos θ_max`，由 `m`、`g`、`θ_max` 物理量推出），其上界才是 CH——D-057/D-058 把该键笼统标 CH，本文**补上**这一未定分类，**非静默改写**。**可行性与"不绑定"结论**：`a_max_up` 的能力上限为 `T_max/m − g = 29.42 m/s²`（`T_max = 4·kT·ω_max² = 39.2266 N`，TWR = 4.0，**DV**），故建议值 `0.5·g` 有 6× 余量、**竖直限幅是"指令整形"而非"能力门槛"**；**水平真正的约束是倾角而非推力**——`a_horiz,max = g·tan θ_max = 5.66187 m/s²`，而 `T_max` 允许的倾角达 **75.52°**（远未绑定）⇒ **加大 `max_thrust_N` 不能提高水平机动能力**；`max_thrust_N` 下界 `m·g/cos θ_max = 11.3237 N`，能力上限余量 `3.464×`。**内环核对**：最坏滚转力矩 `2·kT·ω_max²·a = 3.46717 N·m`（限幅 5.0，69%）；`torque_limit/Ixx = 681.5 rad/s²` ≫ `u_max = 60` ⇒ **内环绑定限幅是 `u_max` 而非 `torque_limit`**。**建议值（未落盘）**：位置环 `ω = 0.5` rad/s ⇒ `kp = 0.25 1/s²`、`kd = 0.9 1/s`（`ζ=0.9`）、`ki = 0.1 1/s²`；高度环 `ω = 1.0` rad/s ⇒ `kp = 1.0 1/s²`、`kd = 1.8 1/s`、`ki = 0.5 1/s²`；带宽排序 `ω_rate(20) ≳ ω_att(2) ≫ ω_alt(1.0) > ω_pos(0.5)`（**给数值**，承 D-057 §11.4）；`integral_limit` 明确为**数值保护、正常不生效**，并**诚实标注其时间尺度依赖**（`ξ = ∫e dt` 的有效界限随工况时间尺度变化）——重定义 `ξ̃ = ξ/dt` 的备选**登记为 `P4-3-O-1`**，本文**不改** D-058 §2.2 已冻结的状态定义。**装配边界**：**唯一组合根**负责"配置→对象"（计算派生量、抽取 `θ_max`、校验嵌套与可行性），三条硬性规则——控制器**只接受已注入配置对象**（**永不**接受 `QuadParams`/`ParamLoader`/读文件，A7/D-038）、组合根**单向只读不回写**、组合根**不做控制计算**；**`θ_max` 单一来源**：从**同一个** `AttitudeControlParams.max_tilt_rad` 一次读取、两处注入，使嵌套条件 `θ_max,outer ≤ θ_max,attitude` **结构性成立**（并有**无需物理知识**的接口级测试）；**采样保持适配器**（`P4-O-5` 的落地形态，**不改管道**）：外环较慢输出按 `(AttitudeReference, total_thrust_N)` **原子**更新并保持，管道仍按 `dt_control_s` 调用，六条规则含"**必须同时**替换两者"（否则短暂出现"新方向+旧推力"，破坏 D-056 的一致性不变量）、"传外环周期时管道**响亮失败**"（D-052 的有意保护）、"`AllocationFeedback` 只进管道、不外泄给外环"；适配器**无积分、无增益、无饱和逻辑**。**`yaw_ref` 裁决（`P4-2-O-8`）**：**`AltitudeReference` 必须携带必填 `yaw_ref_rad`**——否则外环只能假定 `ψ_ref = 0`，把一个**参考自由度静默钉死**，且调用方**无法**表达"定高同时保持航向"这一最基本需求；**不同步水平字段**（否则两类型等价、`AltitudeController` 沦为冗余；保留两类型的价值正是"**用类型表达限制**"——`AltitudeReference` 在类型层面**无法**表达水平需求）。**诚实标注**：D-057 §2.1 的 `AltitudeReference` 行**漏列**该字段，与本文裁决不一致，**不修改** D-057（约束 ⑦），**登记待同步 `P4-3-O-2`**。**关闭 `P4-O-1`**：外环常量**全部**来自**既有**配置组（`body.mass_kg`、`environment.gravity_mps2`、`control.attitude.max_tilt_rad`、`control.limits.max_thrust_N`、`control.altitude`/`position`），**无需**新增"外环常量组"（惯量外环**不需要**）。**校验规则**：`kp>0`、`kd≥0`、`(ratio_)ki≥0`（**允许 0**）、`ratio_max_down ∈ (0,1]`、`integral_limit>0`，并**新增** `a_max_up ≤ T_max/m − g`（`CL-5`"限幅必须有意义"在**外环**的推广——不仅须为正，还须**在下层能力之内**）。**阶段划分**：Phase 4-4 = **参数落盘 + schema 落地**（写 YAML、空占位类→类型化类、`schema_version` 2.3.0→2.4.0、新增 `CL-*`、更新基线哈希，**仍不写 controller**）；Phase 4-5 = 外环实现；Phase 4-6 = 外环验证。**新开放项 `P4-3-O-1…O-3`**：`integral_limit` 时间尺度依赖、D-057 的 `yaw_ref_rad` 行待同步、`integral_limit` 是否分轴。**未关闭任何非 4-x 既有开放项** | PROPOSED (Phase 4-3 参数体系与装配设计，待审核) | `docs/control/phase4_parameter_assembly_design.md`（§1 量纲、§2 `control.altitude`、§3 `control.position`、§4 CH/DV/ST、§5 建议值与推导、§6 可行性交叉校验、§7 装配边界、§8 `yaw_ref` 裁决、§9 校验规则、§13 开放项）；依据 `parameter_management.md`（SEP/V/§4.1/§6）、`baseline_vehicle.md`（CF-15）、CL-1、CL-4、CL-5、CF-7、D-040、D-043、D-045、D-049、D-050、D-051、D-052、D-056、D-057、D-058 |
| D-060 | **Phase 4-4 外环参数落盘与类型化支持（schema 2.3.0 → 2.4.0）**：把 Phase 4-1/4-2/4-3 的外环设计**落盘**——`core/params/schema.py` 的 `AltitudeControlParams`（6 键）与 `PositionControlParams`（4 键）由**显式空占位类**改为**类型化数据类**；`core/params/loader.py` 增加两个组的专用读取器与校验；`configs/quad_params.yaml` 填充两组参数并把 `control.limits.max_thrust_N` 由 `null` → **`20.0`**；`schema_version` 提升为 **2.4.0**。**本阶段只做参数体系，不实现 controller**（`controllers/position/*.py` 仍为 **0**）、**不改 Phase 3B 控制律**（`control.rate`/`control.attitude`/`core/mixer`/`controllers/**` 全部未动）、**不修改 `ControllerPipeline`**、**保持 `OuterLoopCommand`**、**`AllocationFeedback` 不进入外环**。**版本升级分析（本次核心）**：2.4.0 是 **ADDITIVE**（**非破坏性**）——无任何既有键被重命名或改变语义，且两个新组**保持可选**（`null` 合法，承 CL-1：外环已设计但**未实现**，『未配置』仍是诚实状态），⇒ **2.3.0 的文件仍可装载**；与 2.3.0 那一次（**破坏性**：`max_tilt_rad` 迁组 + `control` 组类型化并把 `rate`/`attitude` 变必填）性质不同。提升版本的理由是**键集增长**（`parameter_management.md` §4.2）；**没有**沿用『仅改数值则版本不变』（同条另一款），因为本次**新增了键**而非只改数值。**`ki` 采用比值派生（裁决 D-059 方案 ②）**：两组均**不设** `ki_*` 键，只设无量纲 `ratio_ki_altitude` / `ratio_ki_position`，`ki = ratio_ki · kp` 由装配层计算 ⇒ **`CL-4` 的『`ki_*` 必须严格为正』对该组不适用**，于是**纯 PD 外环**（`ratio_ki = 0`）可在**不修改任何 Phase 3B 冻结内容**的前提下表达——这正是选方案 ② 的理由。**单位纪律**：外环 `kp` 是 **1/s²**（位置误差→加速度），与 `kp_rate`/`kp_att` 的 **1/s** **量纲不同**；`kd` 为 1/s；积分状态 `ξ` 为 **m·s**。**刻意不落盘的派生量**（避免双数据源，`parameter_management.md` §6）：`ki_*`（由比值派生）、`a_max_down_mps2`（由 `ratio_max_down_altitude · g` 派生）、`a_max_horizontal_mps2`（由 `θ_max` 与当步竖直力**逐步导出**，`P4-FV4`）——三者写入文件即为第二数据源。**下降侧用比值（结构性安全）**：`ratio_max_down_altitude ∈ (0, 1]` ⇒ `a_max_down ≤ g` **结构性成立**；由 **`P4-FV9`** 的物理地板（推力不能为负）决定。若用绝对键，用户可填超过地板的**永不生效**的值，正是 `CL-5` 要防的**静默失效参数**。**新增校验规则 V15（本阶段新提，已写入 `docs/parameter_management.md` §5）**：`a_max_up_mps2 ≤ max_thrust_N / m − g`——`CL-5`『限幅必须有意义』从『必须为正』推广到『**必须可达**』；超出即『任何周期都立即饱和』，退化为永久钳位而非指令形状。**它是跨组校验**（同时需要 `body.mass_kg`、`environment.gravity_mps2`、`control.limits.max_thrust_N`、`control.altitude.a_max_up_mps2`），故置于装载器的组间检查；`g` **取自 `environment.gravity_mps2` 而非硬编码常量**，否则与 `P4-FV9` 的下降侧地板不一致；`max_thrust_N = null` 时**跳过**（CL-1：未配置不等于错误）。**空组语义变更（已测）**：2.4.0 之前 `{}` 表示『未设计的空组』并被接受；现在两组有冻结键集，`{}` 是『缺全部增益』⇒ **硬错误**（与 `rate`/`attitude` 一致），而 **`null` 仍合法**。**`yaw_ref` 接口同步（关闭 `P4-3-O-2`）**：`docs/control/phase4_interface_design.md` 的 `P4-I-2` 补第 5 项——**`AltitudeReference` 的 `yaw_ref_rad` 为必填**（裁决 `P4-2-O-8`），并说明**不同步水平字段**的理由（否则两类型等价、`AltitudeController` 沦为冗余；保留两类型的价值是『**用类型表达限制**』）与校验口径（有限即可，**不设范围**，偏航是周期量）；对象总表同步补该字段。**基线文档同步**：`docs/reference/baseline_vehicle.md` 更新 schema 标注、§4 当前哈希（`c479b5ef…b02ee28`）与哈希历史；`tests/fixtures.py` 的 `SYNTHETIC_SCHEMA_VERSION` 跟随。**新增测试**：`tests/unit/test_control_params.py` 新增 §11『Phase 4-4 外环组』共 **26 项**——类型化与填充、**量纲（`kp = ω²` 使单位成为 1/s² 而非 1/s）**、`ki` 为派生量且**不存在该属性**、YAML **不含任何派生量**、下降比值不破物理地板、V15 的**拒绝与边界接受**两侧、`max_thrust_N` 清过 `m·g/cos θ_max` 下界（**DV**）、**水平权限来自倾角而非推力**（`a_horiz,max = g·tan θ_max = 5.6618720173484425`，而推力允许的倾角远大于姿态上界）、非正 `kp`/负 `kd`/负比值/越界比值/非正积分界/非正上升界/能力越界**全部被拒**、**`ratio_ki = 0` 被接受**（纯 PD 可达）、position 组**拒绝竖直键**、非映射值被拒、**空组被拒且 `null` 仍合法**；另把『禁止硬编码字面量』集合与『配置含全部键』检查扩展到外环。**测试总数 538 → 566**（其中 `test_control_params.py` 89 → 117）。**一处遗留（登记 `P4-4-O-1`）**：`control.altitude`/`control.position` **仍为可选**——是否按 D-045 先例改为必填，应在**外环实现**落地时裁决；**本阶段不改**，因为外环尚不存在，强制必填会拒绝合法配置 | ACCEPTED-PENDING-REVIEW (Phase 4-4 参数落盘，待审核) | `core/params/schema.py`（两组类型化）· `core/params/loader.py`（组读取器 + V15 跨组校验 + 移除已死的 `_read_undesigned_control`/`_GroupT`/`Callable`）· `configs/quad_params.yaml`（两组填充 + `max_thrust_N = 20.0` + `schema_version` 2.4.0 + CH-12…CH-22 注释）· `docs/parameter_management.md`（**新增 V15**）· `docs/control/phase4_interface_design.md`（`P4-I-2` 第 5 项 + 对象表）· `docs/reference/baseline_vehicle.md`（schema + §4 哈希 + 历史）· `tests/fixtures.py` · `tests/unit/test_control_params.py`（+26 项，共 117）· `tests/unit/test_baseline_config.py`；依据 D-059（参数与装配设计）、D-058、D-057、D-056、CL-1、CL-4、CL-5、D-045、D-049、D-050、D-051、CF-7、`P4-FV9`、`P4-3-D1` |
| D-061 | **Phase 4-6 外环闭环验证层**：新增 `experiments/outer_loop_verification.py` 与 `tests/physics/test_outer_loop_closed_loop.py`（**28 项**）——把 Phase 3B-3c 的**内环**闭环扩展为**全链路**闭环（外环 → 管道 → 速率环 → 分配 → 电机 → 动力学 → 状态）。**组合而非继承** `ClosedLoopVerification`，复用其**验收用 RK4** 与**旋翼力矩复合**两个纯函数：该内环层是 **D-053/D-054 已裁决的交付物**，向其添加外环字段会**改变冻结契约**，故其一**行未改**。Phase 3B-3c 始终以**悬停推力**驱动内环，而外环拥有推力正是本阶段要移除的假设。**六项场景全部覆盖**：① **高度单轴释放**（误差 `0.99875` → **`1.18e-05`**；首周期竖直速度为正、前 10 周期单调递增；倾角恒为 0；水平轴 `< 1e-9`；**积分时序**为每外环周期一次 `dt_outer·e_z`；限幅周期 `gate = 0` 且积分状态**逐位不变**）② **水平位置恢复**（`x` 稳态误差 **`0.0085 m`**；**未激励轴 `< 1e-9`**；首周期加速度方向与推力倾斜方向均正确；远离目标时首周期指令为负）③ **倾角约束**（从未超过 `theta_max`；饱和时**恰等于** `30.000000°`；`T = F_z/cos(theta) = 11.323744 N`，**`1/cos` 耦合在闭环中成立**）④ **推力限制**（见下关键发现）⑤ **零推力退化**（`F_z ≤ eps_F` ⇒ 水平姿态 + **航向精确** + 退化标志；**竖直不等于退化**，两者不混淆）⑥ **完整链路恒等式**（`T_cmd` **透传**至 `Wrench`，RC-8；`achieved_wrench` 回显请求，FP-3；本层独立复合的力矩 == 分配器自述，S-42；时间为纯仿真时间；**两次全新运行逐位相同**）。**关键发现一：推力饱和路径在基线不可达**——`F_z,max = m·(a_max_up + g) = 14.70998 N`，在 `theta_max` 处 `T = 16.98562 N < max_thrust_N = 20 N`，故**必须注入更紧的上界**（测试用 14 N）才可测；验证层因此**允许注入** `max_thrust_N`（**不改任何控制律或增益**，只改外环被告知要遵守的值）。**积分规则未被修改**：`P4-IW-7` 成立（收紧上界使 `THRUST_LIMIT` 由 0 → 43 周期却**未增加**任何仅由推力引起的竖直冻结）；且**无隐式重置**——竖直积分**不被断言单调**（车辆超调后误差变号、积分随之回落），改为以 `dt_outer·\|e\|` 为上界约束逐周期差分以排除**不连续跳变**。**关键发现二（缺陷，已修复，独立提交 `3f353a8`）**：`build_reference_rotation` 原以 `x_b = normalize((z_w × b) × b)` 构造机体 x 轴，对 **`+x_w` 倾角**（水平恢复方向）给出 `x_b = −h`，即参考姿态含 **180° 偏航**，闭环表现为未激励轴横向漂移（最大 **`0.62 m`**）。**为何测试未抓到**：该矩阵**正交、det = +1、`R·z_b = b`** 三条全成立，而 Phase 4-5 恰好**只断言这三条 + `x_b` 与 `b` 正交**——**全是必要条件、无一条充分**。**修复**：`x_b = normalize(h − (h·b) b)`、`y_b = b × x_b`、`z_b = b`（**定义式**，任意倾角皆正确、`b = z_w` 时无需特例退化为 `x_b = h`；推力与航向平行时**显式拒绝**，该情形本平台不可达）。**证据**：横向漂移 `0.62 m` → **`~1e-15`**；小俯仰参考四元数由 `w ≈ 0`（180° 偏航）变为 `w ≈ 0.9995`；`quaternion_from_matrix` 与 `core.state` 的 **169 例往返**始终通过（**从未涉及**该缺陷）。**测试缺口已补**：定义式投影断言（按航向参数化）、**纯 `+x` 倾角 × 5 个航向**回归守卫、零航向不变量、不可达水平推力的拒绝——并已核实这些断言对**旧实现确实失败**。**关键发现三（未改动，登记 `P4-6-O-1`）**：**基线偏航权限远低于控制器限幅**——`torque_limit_body_Nm = 5.0 N·m`，而悬停时**可行**的最大纯偏航力矩仅 **`0.196133 N·m`**（**25.5×**）；其物理来源是 `tau_z,max ∝ (kQ/kT)·T`（阻力力矩与总推力成正比）。后果：偏航由**分配可行性**而非速率环限幅决定，较大偏航指令触发 **`AllocationFailure(NEGATIVE_COMPONENT)`**（正确行为：记录、不修复、执行力矩取零），故悬停附近**偏航无法执行**、航向不变；高度/位置任务**不受影响**（推力**大小**与**方向**解耦）。对照：滚转/俯仰的绑定限幅是速率环 `u_max`（`u_max·Ixx = 0.44 N·m`，远小于 5.0），最坏滚转力矩 `3.467 N·m` 有 69% 余量——**偏航与滚转/俯仰的不对称**正是 `kQ/kT` 量纲为**长度**（`0.02 m`）的体现。**范围声明（本文最重要）**：本阶段结果只说明**在所列举工况上链路自洽且符合冻结设计**，**不是稳定性证明**——**未构造 Lyapunov 函数**、**未声明吸引域**、覆盖的是**列举的 6 类场景**而非参数空间、用的是**验收用 RK4**（`P3B3C-O-1`/D-054 **禁止**提升为 `simulation/integrator`）、被控对象为冻结基线（准静态电机、无阻力、无噪声），故**全部结论不外推到真实飞行器或抗扰性**。**本阶段禁止项逐条遵从**：未改 Phase 3B controller（diff 为空）、未改 `ControllerPipeline`（diff 为空）、未改 mixer（diff 为空）、**未新增参数**（`configs/**` diff 为空，`max_thrust_N` 为**注入**）、**未调参**（全部使用冻结基线值；偏航权限与位置环收敛缓慢均**只记录不改**）；`controllers/position` 的唯一改动是上述**几何缺陷修复**（**独立提交**，供单独裁决）。**新开放项 `P4-6-O-1…O-5`**：偏航权限与力矩限幅不一致、位置环收敛缓慢、验证层用 `dt_physics_s = 0.005`（基线 0.001，轨迹逐位相同，收敛性研究属 Phase 6）、分配失败下的闭环行为（与 `P3B3C-O-2` 同源）、外环整链抗饱和。**验证**：`pytest` **652 passed**、`ruff` 干净、`mypy` **47 文件 0 问题** | DELIVERED-PENDING-REVIEW (Phase 4-6 外环闭环验证，待审核) | `experiments/outer_loop_verification.py` · `tests/physics/test_outer_loop_closed_loop.py`（28 项）· `docs/control/phase4b6_verification.md` · `experiments/__init__.py`（导出）· `controllers/position/orientation.py` + `tests/unit/test_position_controller.py`（**独立提交 `3f353a8`**）；依据 D-052、D-053、D-054、D-057、D-058、D-059、D-060、P4-S-3、P4-IW-7、P4-FV9、P4-CP-3、P4-ZT、RC-8、FP-3、S-42、AS-4、NF-1、FB-4、CF-7 |
| D-062 | **Phase 4 已完成冻结状态登记（索引补录，非新裁决）**：本行**不重新设计、不修改任何 Phase 4 规则**，只把 **Phase 4 各轮已完成的冻结决策补录进 ADR 索引**，消除 Phase 5 架构审计发现的登记缺口（`P5-O-5`）。**背景**：Phase 4 分六轮推进，其裁决虽已由 D-056…D-061 逐条登记，但 `docs/architecture.md` §10.10–§10.14 的标题长期停留在"进行中"或"已交付，待审核"，与负责人实际已批准的状态不一致；且 **Phase 4-5（外环实现）当时受"禁止新增 D 项"约束而未留 ADR 行**。本行据实补齐状态，**不改动任何裁决文本**。**已冻结并确认的四条主线**：① **接口**（**D-056** `phase4_interface_design.md`）——`PositionReference` / `AltitudeReference` / `OuterLoopCommand` 三个新契约对象；**首次显式定义推力输出契约**（外环是 `total_thrust_N` 的**唯一所有者**，`F_cmd_w = m(a_des_w − g_w)`，`T = ‖F_cmd_w‖`，倾角约束 `F_h,max = F_z·tan θ_max`；外环饱和与混控可实现性判定**互不替代**，FB-1）。② **外环数学**（**D-057** `phase4_outer_loop_design.md`）——误差、增益、力向量合成、`AttitudeReference` 生成（**Gram–Schmidt**，无欧拉角、无万向节锁定）、平行退化规则。③ **外环控制器**（**D-058** `phase4_outer_controller_design.md`）——状态定义、离散时序、**条件积分（冻结不清零，同 RC-AW4）**、零推力退化规则、两控制器**一致性证明**（高度环 = 位置环在零水平误差上的限制）。**参数体系**（**D-059** `phase4_parameter_assembly_design.md`）——键集、单位与量纲（外环 `kp` 为 **1/s²**，非 1/s）、CH/DV/ST 分类、**`ki` 由比值派生**（使 `CL-4` 的"`ki_*` 必须严格为正"不适用，纯 PD 外环无需改 Phase 3B）、下降侧用**比值**使 `a_max_down ≤ g` **结构性成立**、装配边界。**参数落盘**（**D-060**）——两组类型化、`max_thrust_N = 20.0`、`schema_version` **2.4.0**、新增校验 **V15**、`AltitudeReference.yaw_ref_rad` 补为必填。④ **验证**（**D-061** `phase4b6_verification.md`）——全链路闭环验证层 `experiments/outer_loop_verification.py` + **28 项**物理验证；六项场景（高度单轴释放 / 水平恢复 / 倾角约束 / 推力限制 / 零推力退化 / 链路恒等式）全部覆盖；并**发现并修复**姿态参考构造的 **180° 偏航缺陷**（独立提交 `3f353a8`）；另记录两项发现（**基线偏航权限**仅 `≈0.196 N·m` 而限幅为 `5.0 N·m`，故悬停附近偏航实际不可执行；位置环收敛缓慢）——均**只记录未修改**。**Phase 4-5（外环实现）的补录**：该轮受"禁止新增 D 项"约束，未留 ADR 行。据实登记为：**已交付并经负责人批准**——`controllers/position/` 下 `altitude.py` / `controller.py` / `channels.py` / `orientation.py` / `__init__.py`，以及 `controllers/reference.py` 新增的外环契约对象；其行为由 `tests/unit/test_position_controller.py`（**58 项**）与 D-061 的闭环验证共同锚定。**状态**：Phase 4 **全部完成并冻结**；`P4-4-O-1`（两组是否改必填）、`P4-6-O-1`（偏航权限）、`P4-6-O-2`（位置环收敛速度）**保持开放**（见 `phase5_open_items.md`）。**本行不改动 D-056…D-061 任何一条**，也不重开任何已冻结项 | FROZEN (Phase 5-1 索引补录；记录 Phase 4 已完成状态) | 补录依据：`docs/control/phase5_architecture_audit.md`（审计发现 `P5-O-5`）· `docs/control/phase5_open_items.md` §5.1；所登记对象：D-056（接口）· D-057（数学）· D-058（控制器）· D-059（参数与装配）· D-060（参数落盘）· D-061（闭环验证）· Phase 4-5 实现交付物 |
| D-063 | **正式仿真架构冻结（Phase 6-0）**：新增 `docs/simulation/phase6_simulation_architecture.md`，冻结 `simulation/`（**L4**）的目录边界、模块职责、数据流、时间模型与 V1 物理边界。**本阶段只写设计、不写代码**（未创建任何 `simulation/*.py`，仅 `.gitkeep` 占位）；未修改 `controllers` / `core` / mixer / `configs` / 参数 schema。**最高优先级约定：`verification ≠ simulation`**——`experiments/`（L5）是**验证层**，`simulation/`（L4）是**正式仿真层**，两者**目的、积分器、推力来源、状态反馈、时钟均不同**。冻结**三条不可逾越的界线**：① **验证层 RK4 不得提升或复制为正式积分器**（强化 **D-054① / `P3B3C-O-1`**：把捷径带进产物即把捷径带进产物）；② **验证层不得被正式仿真层 import**（反之可以，A5）——否则它变成生产依赖；③ **两者结果不可互相替代**（验证输出不是仿真结果；仿真输出不构成对冻结设计的证明）。**为何必须分开而非一套代码两用**：验证层的价值来自其**独立性**（用另一条路径检错）；若正式仿真复用它，两者共享实现，**同一缺陷会在两处同时成立**——这正是 Phase 4-5 的 180° 偏航缺陷只在 Phase 4-6 独立闭环中被发现的反面教训。**目录结构（七个模块）**：`simulation/runner`（装配与驱动）· `scheduler`（仿真时钟与三速率仲裁）· `integrator`（正式积分器，**独立实现**）· `dynamics`（**力/力矩聚合**后**调用** `core/dynamics`）· `motors`（**旋翼动力学**后**调用** `core/motor`）· `sensors`（真值→测量）· `environment`（重力，V1）。每模块给出**职责/输入/输出/持有状态/参数来源/禁止依赖**。**依赖方向**：`simulation/` 可依赖 `core/**` 与 `controllers/**`（**A1 明确允许**，因 L4 在 L3 **之上**）；**`controllers/` 不得依赖 `simulation/`**（A1/A2，本文重申为强制）。**关键澄清**：`scheduler` **调用** `controllers` 但 `controllers` **不 import** 它——"被调用"不等于"被依赖"。**与既有模块的边界（防重复实现）**：`core/dynamics` 拥有**方程**、`simulation/dynamics` 只拥有**聚合**；`core/motor` 拥有**准静态映射**、`simulation/motors` 只拥有**转子动态**；`integrator` **独立实现**（D-054①）。**禁止**在 `simulation/` 重写已冻结的方程或映射。**动力学的 V1 冻结**：状态沿用 `core/state.QuadState`（13 维，**不新增维度**）；输入 `Wrench` + 环境力/力矩；输出**状态导数**（调用已冻结的 `core/dynamics`）。**为何 V1 只采用刚体模型**（五条）：① 每新增物理模型都引入**当前验证体系无法覆盖的新未验证面**（Phase 5 矩阵已明列抗扰/噪声/真机性能**未证明**），同时引入气动+地效+噪声会使异常**无法归因**；② 控制律按**刚体+准静态电机**设计，须先让仿真在**同一模型**上复现设计行为，才能区分"控制器问题"与"模型失配"；③ **气动参数在现有参数集中不存在**，引入需新物理参数 + ADR + 哈希更新，属**独立工作**；④ 与 `assumption.md` A-05/A-06/A-07/A-12 的**已冻结假设一致**，不产生新分歧；⑤ 边界**显式声明**、扩展**预留接口**，故后续扩展是**加法而非重写**。**明确不含**：气动阻力/桨叶挥舞、地面效应、风/阵风（均登记为 `environment/` 的扩展接口，`F_dist`/`τ_dist` 通道预留）。**时间模型**：**仿真时钟是唯一时间源**（`t = step_index · dt_physics_s`），**任何模块禁止读墙钟**（`forbid_wall_clock`）。三速率（physics / control / sensor）与 `log_rate_hz` 的关系冻结为机制并须**装配期硬校验、响亮失败**（沿用 D-052 的 `dt` 校验纪律，**不允许静默取整**）：`dt_physics_s` 必须整除更慢的环周期；`control_rate_hz ≤ 1/dt_physics_s`；`log_rate_hz ≤ control_rate_hz`。**调度四条**：命令在物理子步内**零阶保持**（AC-24）；测量在控制周期内**零阶保持**；控制决策作用于**下一步**状态（因果性保 AC-22 的一步延迟）；控制器**不得**看到未来状态。**电机模型**：链路固定为 `n_cmd = ω²`（mixer 输出，CF-11/D-022）→ `simulation/motors` （**唯一持有旋翼状态**）→ `ω` → `core/motor.rotor_forces` → 旋翼力/力矩 → `simulation/dynamics` 复合为 `Wrench`。**一阶模型 `τ_m·dω/dt = ω_cmd − ω` 的处理**：**接口支持、V1 默认关闭**——因 **CF-9 冻结准静态电机**（`first_order_time_constant_s = 0.0`，硬约束 V13），且滞时常数**当前参数集中无承载**，默认开启会**立即与冻结裁决冲突**；但 §9.2 明确要求"电机延迟"鲁棒性测试，故保留有状态实现能力。冻结离散形式：`τ_m = 0 ⇒ ω(k+1) = ω_cmd(k)`（**准静态，须逐位退化、不经过浮点除法**，以便与既有验证结果逐位对比）；`τ_m > 0 ⇒ ω(k+1) = ω(k) + (dt/τ_m)(ω_cmd − ω)`，并须装配期校验 **`dt/τ_m < 1`**（否则显式欧拉振荡）。饱和复用 `core/motor` 既有界，**不新定义**。`simulation/motors` **不做分配**，分配失败按既有契约**记录并继续**（AS-4/NF-1/FB-4）。**传感器模型**：冻结原则——**控制器不得直接读取真实状态**，其状态入口**唯一**是传感器测量；链路为 `true state → sensor model（偏置+噪声+采样保持）→ measurement → controller`。V1 的 IMU 含四项：陀螺（`ω_meas = ω_true + b_g + η_g`）、陀螺偏置**随机游走**、加速度计（**比力** `R_wbᵀ(a_true − g_w) + η_a`，Body FLU）、按 `dt_sensor_s` 采样并零阶保持。**参数已存在**，无需新增：`estimation.imu_gyro_noise_std_radps` / `imu_accel_noise_std_mps2` / `imu_bias_random_walk` / `estimator: ideal`（**当前均为 0 / ideal**）。实现纪律：随机数只用由 `random_seed` 派生的**局部 RNG**（禁全局 RNG）；**`std = 0` 时不得消耗随机数**（否则同种子在不同噪声配置下产生不同序列，破坏可复现对比）；**比力而非绝对加速度**（IMU 模型最常见的符号错误点）；**偏置是状态且显式可重置**，控制器不得持有或修改。**V1 诚实定位**：`estimator: ideal` 表示**当前无估计器**，故 V1 是"**理想传感器 + 可选噪声**"，**不是**"有估计器"；**估计器仍未实现**（原路线图 Phase 5 实际未开始）。GPS/磁力计/量测延迟留作未来扩展。**验证路线（只设计不执行）**：**基础**——悬停、姿态阶跃、高度阶跃、位置阶跃（同工况但**经传感器+正式积分器+转子动态**；与 Phase 3C/4-6 结果**不一致本身即发现**）；**鲁棒性**——质量变化、惯量变化、传感器噪声、电机延迟（参数摄动通过**注入不同 `QuadParams` 对象**实现，规则 A6/A7 允许，**不得修改配置文件**）；**极限**——饱和、分配失败（即延期中的 `P3B3C-O-2` 的落地设计）；**可复现性贯穿**——每个结果须记录 `baseline_id` + 两份配置 SHA-256（SEP-3）+ git commit + 假设编号 + **噪声/滞后是否启用** + 未通过条目。**Phase 6 实现边界**：允许创建七模块 `.py`、**独立实现**积分器、实现转子动力学（默认准静态）、传感器（默认零噪声）、调度器与 runner、注入式摄动扫描；**禁止**提升/复制验证层 RK4、`controllers` import `simulation`、正式仿真 import `experiments`、在 `simulation/` 重写 `core/dynamics` 方程或 `core/motor` 映射、V1 引入气动/地效/风、引入估计器/MPC/LQR/调参、控制器读真值、任何模块读墙钟、把仿真结果表述为稳定性证明。**一处需确认的口径（`P6-0-O-3`）**：CF-11 说"开方在 `core/motor`"，但一阶滞后作用在 `ω` 上，`simulation/motors` 须把 `n_cmd` 开方得 `ω_cmd`。本文的分工是"**`simulation/motors` 处理指令、`core/motor` 处理物理映射**"，两者职责不重叠；请确认。**新增开放项 `P6-0-O-1…O-6`**：`dt_sensor_s` 参数载体（建议先复用 `control_rate_hz` 以免改配置）· 转子滞时常数载体（建议 V1 保持 0，先解 CF-9 再开）· 开方分工口径 · 估计器缺失须显式登记 · `environment/` 扰动注入接口形状 · `simulation/dynamics` 是否持有时变状态（建议 V1 不持有）。**与冻结内容的兼容性已逐条核对**（A1/A2/A5/A6/A7/A8、CF-9、CF-11/D-022、D-035、D-052、D-053/D-054、D-056…D-062、SEP/V 规则、`forbid_wall_clock`）：**本文不要求改动任何一条**，其中 D-054① 被**强化**。**本阶段只新增本文档与七个 `.gitkeep` 占位** | FROZEN (Phase 6-0 仿真架构设计，待审核) | `docs/simulation/phase6_simulation_architecture.md`（§0 verification≠simulation · §1 定位 · §2 分层图 · §3 模块职责表 · §4 数据流 · §5 时间模型 · §6 动力学 · §7 电机 · §8 传感器 · §9 验证路线 · §10 实现边界 · §11 兼容性 · §13 新 ADR）；依据 `architecture.md` §2（A1…A8）§3 §5.1 · `parameter_management.md`（SEP/V）· `assumption.md`（A-05/A-06/A-07/A-12）· CF-9 · CF-11/D-022 · D-035 · D-052 · D-053、D-054①、D-061、D-062 · `simulation_params.yaml`（`baseline_id = sim-baseline-1`）|
| D-064 | **Controller Observation Boundary（Phase 6-5）**：冻结 `ControllerObservation` 的最小四字段契约 `state` / `timestamp` / `validity` / `source`。`state` 可复用与 `QuadState` 相同的数值结构，但与 plant truth 是不同语义对象；正式仿真默认路径禁止真值绕过 measurement/observation 边界直入 controller，来源必须显式标记。`validity` 表示整体可用性；provider 生命周期由独立 `ObservationProviderStatus` 管理。Observation 只存仿真时间戳，age/stale 由 scheduler/control boundary 派生，stale threshold 不进入 observation。共享契约位置批准为 `core/contracts/observation.py`，但本 ADR 不授权创建实现。`IDEAL_BENCHMARK` 仅允许显式、可追溯的实验模式，禁止作为 production observation source 或默认来源。当前 `ControllerPipeline` 接口保持不变；未来通过 adapter 或独立 ADR 决定接线。Phase 6-5-d 在获批接线路径及其余开放决策完成前继续阻塞 | FROZEN (Phase 6-5；Approved) | `docs/architecture/D-064-final-proposal.md`；依据 D-063、Phase 6-5 架构审核与人工批准 |
| D-065 | **AllocationFailure Actuator Policy Boundary（Phase 6-5）**：批准独立 `ActuatorPolicy` 边界，固定数据流为 `AllocationResult \| AllocationFailure → ActuatorPolicy → ActuatorDecision → Plant`。`ActuatorPolicy` 不属于 controller、mixer、motor 或 runner；runner 未来可装配/调用但不拥有策略。批准 `ActuatorDecision` 作为未来契约，冻结四个字段概念：`actuator_command`、`decision_status`、`failure_reason`、`timestamp_context`；时间只来自显式仿真时间。事件分类必须保持独立：controller saturation、`AllocationFailure`、motor state limiting、physical limitation，禁止合并为单一 fault flag。首次失败、连续失败、恢复、reset 与 logging 归 `ActuatorPolicy` 生命周期管理。V1 failure action 延期：hold previous command、zero command、reject step、terminate simulation 均不构成当前默认行为；不得借本 ADR 静默选择任何 fallback。Phase 6-5-d 继续阻塞，直至具体失败动作与 D-064 observation 接线另行获批 | FROZEN (Phase 6-5；Approved) | `docs/architecture/D-065-proposal.md`；依据 D-024、D-028、D-034、Phase 6-5 架构审核与人工批准 |
---

## 10. 开放问题 (Open Items)

### 10.1 Phase 1 已解决

| ID | 问题 | 结论 | 决策 |
|---|---|---|---|
| O-1 | 参数装载器落盘位置 | **`core/params/`** | D-010 |
| O-2 | 数值方法配置的归属 | **`configs/simulation_params.yaml`** | D-011 |
| O-3 | 控制增益是否与物理参数同文件 | 保持同文件、独立 `control:` 分组 | D-011 |
| O-4 | 机架布局与旋翼 `id`/`spin` 编号规则 | **X 布局，编号与转向已冻结** | D-013 |
| O-5 | 高度控制器的归属目录 | **并入 `controllers/position`** | D-012 |
| O-6 | 状态向量的正式布局 | **13 维冻结定义** | D-014 |
| O-8 | 包管理 / 测试框架 | **`pyproject.toml` + pytest**（ruff/mypy 已配置） | D-016 |

### 10.2 Phase 1 审核已裁决（本次同步）

| 编号 | 事项 | 裁决 | 决策 |
|---|---|---|---|
| **AS-1** | 电机模型 | **准静态**（`τ_m = 0` 硬约束，状态维持 13 维） | D-018 |
| **AS-2** | 质心位置 | **与机体系原点重合**（`com_offset = [0,0,0]`） | D-019 |
| **AS-3** | 执行机构 | **采纳限幅模型**（转速上下限 / 推力非负 / 不可反转） | D-020 |
| **AS-4** | 可行性与失败策略（N-8） | **SA-3 整体缩放 + P-2 不可实现检测**；不可修复时返回 `AllocationFailure`，禁止 clip / 静默修改 | D-024 |
| **MI-1 / N-3** | 饱和策略 | **SA-3 整体缩放** | D-021 |
| **MI-2 / N-4** | 分配器输出 | **`n = ω²`**（不开方） | D-022 |
| **N-2** | `first_order_time_constant_s` | 取 **`0.0`**（CF-9） | D-018 |
| **N-5** | `com_offset_body_m` | 取 **`[0,0,0]`**（CF-8） | D-019 |
| **N-6** | `simulation_params.yaml` | 保留 **baseline 标识**（`status: baseline` + `baseline_id`） | D-026 |
| **N-10** | 旋翼位置 | **确认为 `arm_length_m` 派生量**（不存储） | D-025 |
| **N-11** | `AllocationFailure` 的上层处置策略 | 分配器只返回结果；控制层禁积分累积 + anti-windup 接口；实验层记录四字段；禁止隐藏失败 / 自动 clip / 自动终止 | D-028 |
| **O-2b** | 参数文件分离 | **冻结**，不可合并（SEP-1…SEP-4） | D-023 |

### 10.3 仍需负责人裁决

| ID | 问题 | 现状 | 影响 |
|---|---|---|---|
| **O-7** | `results/` 产物格式/命名及是否入库 | **已裁决：不阻塞 Phase 2**（D-029），仍在跟踪 | 展示与复现 |
| **O-9** | 开源许可证 | **未定**，故仓库与 `pyproject.toml` 均无 LICENSE；**不阻塞 Phase 2**（D-029） | GitHub 展示、导师材料 |
| **O-10** | 是否引入 CI；"参数污染检查"是否作门禁 | **已裁决：不阻塞 Phase 2**（D-029），建议 Phase 6 前引入 | 验证体系 |
| **N-1** | 物理参数数值（mass / inertia / arm length / k_T / k_Q / gravity…） | ✅ **已解决**（Phase 2.6 / CF-15 / D-031）：基准值已填入并冻结，标注为 `simulation baseline` / `not physical identification` | **真实车辆**数值仍未知——需实测辨识，属独立工作 |
| **N-9** | `omega_min_radps` / `omega_max_radps` | ✅ **已解决**（Phase 2.6）：`0.0` / `1000.0`，与悬停转速一起给出精确的 `TWR = 4.0` | 电调怠速下限（`omega_min > 0`）作为独立派生基准，未纳入本基准 |
| **N-13** | 增益与限幅（`control.*`） | ✅ **结构已冻结**（D-037，组内键由 D-040/D-043 细化）· **基准数值已填入**（Phase 3B-3a / D-045…D-047，schema `2.3.0`，`simulation baseline`）；`altitude`/`position`/`limits.max_thrust_N` 仍 `null` 待 Phase 4 | Phase 4（剩余三项） |
| **N-7** | 参考/指令向量定义（SD-1）、`SimulationParams` 装载归属（P-1） | **SD-1 语义已定**（`attitude_control_interface.md` AC-6 / `phase3_decisions.md` P3A-O-1）：姿态参考取 `(q_ref_wb, ω_ref_ff)`，`state_definition.md` 内的形式化登记待办；`SimulationParams` 装载归属（P-1）**仍未定** | 接口层 |
| **N-12** | anti-windup 接口的正式签名（`mixer_model.md` MI-8） | ✅ **已解决**（Phase 3A / D-034）：签名冻结为 `AllocationFeedback`（六字段最小集） | 控制器 ↔ 分配器接口 |

### 10.4 Phase 3A 已裁决（本次同步）

Phase 3A（姿态控制接口设计）的评审裁决见 **D-033…D-037**，完整文本与判据见
[`docs/control/phase3_decisions.md`](control/phase3_decisions.md) 与
[`docs/control/attitude_control_interface.md`](control/attitude_control_interface.md)。

| 编号 | 事项 | 裁决 | 决策 |
|---|---|---|---|
| **AC-11 / ①** | 前馈项归属与位置 | **controller 侧**；`controller → wrench → mixer`；**禁止在 mixer 中实现控制补偿** | D-033 |
| **AC-17 / ②** | anti-windup 接口 | **`AllocationFeedback`** 正式冻结：`allocation_ok` / `alpha` / `requested_wrench` / `achieved_wrench` / `failure_reason` / `step_index` | D-034 |
| **P3A-O-2 / ③** | 控制周期参数归属 | **不新增** `simulation_params.yaml` 控制子步键；`dt_control_s = 1 / control_rate_hz` 派生；`baseline_id` 不变 | D-035 |
| **P3A-O-6 / ④** | 姿态环是否带积分 | **无积分姿态环**；积分相关补偿**仅允许**在 `controllers/rate` 设计 | D-036 |
| **P3A-O-4 / ⑤** | `control` 参数结构 | **结构冻结、数值保持 `null`**；Phase 3B 设计控制器后再填 | D-037 |
| **P3A-O-1 / O-3 / O-5 / O-7** | 姿态参考向量正式化、MI-3 前馈位置的形式化登记、新增验证条目编号、条件积分判据 | **未纳入本次裁决**；其中 MI-3 的实际语义已由 D-033 冻结，仅"形式化登记"待办 | 见 `phase3_decisions.md` §5 |

> **编号消歧**：`P3A-O-*` 为 `docs/control/attitude_control_interface.md` §13 的开放项编号。
> 它与本文件 §10.1 的历史 `O-2`（数值方法配置归属）与 `O-6`（状态向量布局）**编号相同但内容不同**，
> 引用时必须带 `P3A-` 前缀。

### 10.5 Phase 3B-1 已裁决（本次同步）

Phase 3B-1（角速率环数学设计）的评审裁决见 **D-038…D-040**，完整文本与判据见
[`docs/control/phase3b1_decisions.md`](control/phase3b1_decisions.md) 与
[`docs/control/rate_controller_design.md`](control/rate_controller_design.md)。

| 编号 | 事项 | 裁决 | 决策 |
|---|---|---|---|
| **P3B1-O-1 / ①** | 惯量矩阵 `I` 的获取 | **依赖注入**；控制器**不读配置文件**、**不依赖 `ParamLoader`** | D-038 |
| **P3B1-O-5 / ②** | 前馈开关归属与命名 | 归属 **`control.rate`**；两个独立开关 **`enable_rate_ff`** / **`enable_gyro_ff`** | D-039 |
| **P3B1-O-6 / ③** | 增益结构 | **三轴独立**（Roll/Pitch/Yaw 分别配置）；**不采用共享缩放** | D-040 |

**仍在跟踪的 Phase 3B-1 开放项**（见 `phase3b1_decisions.md` §5）：
`P3B1-O-2`（逐轴条件积分，v1 不启用）· `P3B1-O-3`（D 项输入形式）·
`P3B1-O-4`（`control` 填值 + schema 提升 + `bool` 键承载，Phase 3B-3）·
`P3B1-O-7`（`ε_α` 归属）· `P3B1-O-8`（验证条目编号）·
`P3B1-O-9`（**新增**：角加速度前馈是否也需独立开关）。

### 10.6 Phase 3B-2 已裁决（本次同步）

Phase 3B-2（姿态环数学设计）的评审裁决见 **D-041…D-044**，完整文本与判据见
[`docs/control/phase3b2_decisions.md`](control/phase3b2_decisions.md) 与
[`docs/control/attitude_controller_design.md`](control/attitude_controller_design.md)。

| 编号 | 事项 | 裁决 | 决策 |
|---|---|---|---|
| **① / P3B2-O-1** | `AttitudeCommand` 正式定义 | **`{omega_ref_body_radps, alpha_ref_body_radps2}`**；姿态环输出角速度参考 + 角加速度前馈，**无 `Wrench` 字段** | D-041 |
| **②** | 更新 Phase 3A 文档 | **删除**旧 `w_ff: Wrench` 表述（新增 AC-9b）；**`controller → wrench → mixer` 架构保持** | D-042 |
| **③ / P3B2-O-2** | `max_tilt_rad` / `max_yaw_rate` 归属 | 归 **`control.attitude`**；`e_sin_max_xy` 为**派生量不落盘** | D-043 |
| **④** | 数值与 schema | **暂不填数值、暂不升级 schema**（Phase 3B-3 一次性完成） | D-044 |

**仍在跟踪的 Phase 3B-2 开放项**（见 `phase3b2_decisions.md` §7）：
`P3B2-O-3`（参考模型）· `P3B2-O-4`（姿态环独立开关）· `P3B2-O-5`（倾斜限幅分轴）·
`P3B2-O-6`（`ε_e`/`ε_α` 统一口径）· `P3B2-O-7`（验证编号）· `P3B2-O-8`（分离条件强制方式）·
`P3B2-O-9`（**新增**：`max_yaw_rate_radps` 键名确认）。

### 10.7 Phase 3B-3a 已裁决（本次同步）

Phase 3B-3a（控制参数体系迁移与 `ParamLoader` 支持）的裁决见 **D-045…D-051**，完整文本与
逐项版本判定见 [`docs/control/phase3b3a_decisions.md`](control/phase3b3a_decisions.md)。

| 编号 | 事项 | 裁决 | 决策 |
|---|---|---|---|
| **P3B3A-1** | 控制参数的数据结构 | **类型化数据类**；bool 开关为真 `bool`；`rate`/`attitude` **必填**；冻结键集 + CL-4/CL-5 | D-045 |
| **P3B3A-2** | 限幅落盘位置 | `max_tilt_rad` **迁入** `control.attitude`；残留副本被**拒绝** | D-046 |
| **P3B3A-3** | `schema_version` | `2.2.0` → **`2.3.0`**（破坏性键变更） | D-047 |
| **P3B3A-4** | 基准控制数值 | 允许填入（CH 逐键标注，§2.6 可复算）；`kd_rate_*` 明确标注为**声明选择** | D-045 落地 |
| **P3B3A-5** | 本阶段边界 | **不实现控制器**；`controllers/**/*.py` 仍为 0；不改 `core/{state,dynamics,motor,mixer}` 与冻结公式 | — |
| **P3B3A-O-1** | `max_yaw_rate_radps` 键名 | ✅ **已裁决（D-048）**：带单位后缀；禁止 `max_yaw_rate` / `yaw_rate_limit` | D-048 |
| **P3B3A-O-3** | `control.limits` 最终结构 | ✅ **已裁决（D-049）**：仅 `max_thrust_N`；`max_tilt_rad` 归 `control.attitude`；**不得再迁移** | D-049 |
| **P3B3A-O-2** | 基准控制数值的性质分类 | ✅ **已裁决（D-050）**：全部为 **CH**（simulation baseline design choice），**不是 DV / ST** | D-050 |
| **P3B3A-O-5** | `kp_att = kp_rate/5` 取等号 | ✅ **已裁决（D-051）**：**约束不变**，baseline **内移**到 `0.1·kp_rate`（`kp_att = 2.0`） | D-051 |

**仍在跟踪的 Phase 3B-3a 开放项**：
`P3B3A-O-4`（Phase 4 用真实字段替换 `AltitudeControlParams` / `PositionControlParams` 空占位类——
属破坏性 schema 变更，须再走 ADR）。**`P3B3A-O-1 / O-2 / O-3 / O-5` 已全部关闭。**

### 10.8 Phase 3B-3b 已交付（实现阶段）

| 阶段 | 交付 | 裁决 / 澄清 |
|---|---|---|
| **3B-3b-0** | 开源源码实现层调研 `controller_implementation_reference.md` | 无 ADR（调研，证据分【P】/【S】/【G】） |
| **3B-3b-1** | 速率环实现 `controllers/rate/` + 43 项测试 | CL-6…CL-10 |
| **3B-3b-2** | 姿态环实现 `controllers/attitude/` + 59 项测试；AT-10 更正 | CL-11…CL-15；`R3B-O-9` / `R3B-O-10` 已关闭 |
| **3B-3b-3** | 编排边界 `controllers/pipeline.py` + 39 项测试 | **D-052**；开放项 `P3B3B3-O-1…O-5` |
| **3B-3c** | 最小闭环验证层 `experiments/closed_loop_verification.py` + 20 项物理验证 | **D-053**；开放项 `P3B3C-O-1…O-5` |
| **3B-3d** | **控制基线发布** `docs/control/control_baseline_release.md`（只读汇总，**未改动任何代码**） | **D-055**；开放项 `P3B3D-O-1…O-5` |

**闭环实测（冻结基线，5° 滚转释放，2 s）**：`|e_att|` `8.72e-2 → 1.26e-4`（逐周期单调不增）、
分配失败 0、四元数归一化前漂移 `2.2e-16`（阈值 `1e-10`）、速率残差 `≈1.2e-3 rad/s`
——后者比姿态误差衰减慢，正面印证 **D-036**"姿态环无积分不损静态度"（收尾由速率环积分承担）。

**已在 Phase 3B-3c 裁决同步中关闭**（D-054）：`P3B3C-O-1`（**RK4 仅用于验证**——Phase 6
必须独立实现 `simulation/integrator`，**禁止**提升验证层的循环）、`P3B3C-O-3`（`to_rows()`
**接受为 Phase 6 日志基线**，但**非最终冻结 schema**）。**延期**：`P3B1-O-1`（惯量统一
组合入口暂不决定，**保持验证层注入**）、`P3B3C-O-2`（饱和 + 失败的**工况级**测试延至 Phase 6）。

**仍在跟踪**：`P3B3B3-O-1`（是否提供由 `QuadParams` 一键装配的便利构造——与延期的
`P3B1-O-1` 同源）、`R3B-O-11`（`AttitudeReference` 回写 Phase 3A §3.4 草案）、
`R3B-O-6…O-8`、`P3B3C-O-4`（指标计算，Phase 6）、`P3B3C-O-5`（闭环测试时长 / CI），
以及验证条目正式编号登记（`P3A-O-5` / `P3B1-O-8` / `P3B2-O-7`，**新增 20 项闭环断言
同样需要一个编号空间**）。

**Phase 3B-3d 基线发布登记**（D-055）：新增 `docs/control/control_baseline_release.md`——
控制侧只读汇总（组件 / 公式→代码映射 / 已验证·未验证清单 / Phase 4 入口条件 /
ADR 一致性扫描报告）。**本阶段只动文档**：未新增控制算法、未修改 controller 或
`core/mixer`、未进入 altitude/position。**ADR 扫描结论**：§9 共 **55 行**
（`D-001…D-055`）**无缺号、无重复、严格升序、全部 4 列、全部 `FROZEN`**；
D-034/D-045 曾因**正确转义的 `\|`** 在字符计数中看似多列，剔除转义后均为标准 4 列
——**非表格损坏**。**新开放项**：`P3B3D-O-1`（ADR 状态列阶段标注粒度不统一；本轮已**延期**，
见下）、`P3B3D-O-2`（`README.md` 测试数过时 288→**538**，**未授权修改**）、
`P3B3D-O-3`（`regression` 标记**已声明但 0 项**）、`P3B3D-O-4`（大角机动与饱和工况的
闭环证据）、`P3B3D-O-5`（参考项目证据等级停留在【S】，无钉住提交）。

**基线可执行状态（`HEAD = c975022` + 本阶段文档）**：`pytest` **538 passed**
（`unit` 432 / `physics` 106 / `regression` 0；控制相关 250 项）、`ruff` 干净、
`mypy` 40 文件 0 问题。

**Phase 3B-3d 审核结果（本轮）**：**审核通过 —— Phase 3B 控制基线冻结**。
四项确认：`control_baseline_release.md` **接受**；**D-055 登记有效**；
**ADR `D-001…D-054` 审计结果接受**（含"D-034/D-045 的 `\|` 为正确转义、非表格损坏"这一排除结论）；
**Phase 3B 控制基线冻结**。
**关闭 0 项**；**延期 1 项**：`P3B3D-O-1`（ADR 状态列阶段标注统一）**转后续文档维护处理**，
**不阻塞 Phase 4**。`P3B3D-O-2…O-5` 保持未决（各自归属见上段）。
**保持清单**：controller 不改 · mixer 不改 · `AllocationFeedback` 不改 · 不进入 altitude/position。
**下一阶段路径**：进入 Phase 4 **前**先执行 **Phase 4 接口设计**，
**不得直接编码** altitude/position。

> **进入 Phase 4 前的冻结禁止（D-054 ⑤）**：**不得修改** controller、`core/mixer`、
> `AllocationFeedback` 契约。即 **D-033 / D-034 / D-038 / D-041 / D-052 / D-053 全部保持原样**。

---

### 10.9 Phase 4 接口设计（进行中）

**Phase 4 = altitude / position。** 负责人指令：**进入 Phase 4 前先做接口设计，不得直接编码**。
本轮（D-056，状态 **PROPOSED**）只交付**接口契约**：`docs/control/phase4_interface_design.md`。

| 交付面 | 内容 |
|---|---|
| 接口对象 | `PositionReference` · `AltitudeReference` · `OuterLoopCommand`（**新增**）；`AttitudeReference`（复用） |
| **推力通道** | **首次显式定义**：外环是 `total_thrust_N` 的**唯一所有者**；`F_cmd_w = T·R_wb(q_ref)·ẑ_b`（落实 AC-6 ④ 的"力向量 + 偏航角"）；**外环饱和 vs 混控判定**分工 |
| 时序 | 外环周期 > 内环 `dt_control_s`；外环 `dt` 与 D-035 同构；**采样保持**语义冻结 |
| 分层 | 外环 L3，不 import `core/dynamics`/`core/motor`/`core/mixer`，**不消费 `AllocationFeedback`** |
| 兼容性 | `AttitudeReference`/`AttitudeCommand`/`AllocationFeedback`/`ControllerPipeline.step`/`Wrench`/`QuadState` **均无需改动** |

**仍开放（`P4-O-1…O-6`，须裁决或后续阶段决定）**

| ID | 事项 |
|---|---|
| `P4-O-1` | 外环常量（质量/重力）的**注入载体**（悬停前馈需要；**必须注入**，禁止读文件） |
| `P4-O-2` | `position_rate_hz` 落在**哪个文件**、是否新增键（原则已冻结，位置未定） |
| `P4-O-3` | 外环**抗饱和机制**（`AllocationFeedback` **明确不得**路由到外环） |
| `P4-O-4` | `dt_position_s / dt_control_s` **非整数**时的处理（**禁止静默取整**） |
| **`P4-O-5`** | **外环如何与已冻结的 `ControllerPipeline` 组合**（新增外层编排 vs 扩展 D-052 为四段）——**触及已冻结裁决，本轮不裁决；可能需修订 D-052** |
| `P4-O-6` | 外环 `status()` 形状与饱和标志命名 |

> **未关闭任何既有开放项**：`P3A-O-1`（SD-1 文档同步）与 `P3A-O-3`（MI-3 登记）**保持未决**；
> `P3B1-O-1`/`P3B3B3-O-1`（惯量入口）**未处置**；P4-T-3 新增了一个饱和来源，
> **扩大**了延期中的 `P3B3C-O-2` 范围。

> **停止点**：本轮**未写任何外环代码**（`controllers/position/*.py` = 0）。
> 下一步取决于负责人裁决：先批准契约条目并裁决 `P4-O-1…O-6`，
> 之后才进入外环**控制律设计**（数学），**再之后**才是编码。

---

### 10.10 Phase 4-1 外环数学设计（已冻结，已批准）

**Phase 4-1** = altitude/position **外环数学**设计（负责人指令：完成外环数学设计文档）。
交付 `docs/control/phase4_outer_loop_design.md`（D-057，**PROPOSED**）。
**纯数学**：不写代码、不改 config/schema、不改 D-033…D-056 任一条、不扩展 `ControllerPipeline`。

| 交付面 | 内容 |
|---|---|
| 总结构 | 几何级联：竖直 + 水平通道**都先产出加速度量纲** → 合并 → 力向量 → **同时**给出 `(T_cmd, q_ref_wb)` |
| 高度环 | `e_z = z_ref − z`；`a_des,z_w = a_ref,z + kp·e_z + kd·e_vz + ki·ξ_z`；饱和**非对称**；**`a_z,min ≥ −g` 硬约束** |
| 位置环 | `a_des,xy_w`（仅 `x_w`/`y_w`）；饱和为**方向保持模长缩放**（逐分量 `clip` 会产生**未命令的转向**） |
| 推力向量 | `F_req_w = m(a_des_w − g_w)`；`F_h,max = F_z·tan θ_max`；**顺序承重** |
| **倾角耦合** | `T_cmd = F_z / cos θ` ⇒ 倾斜**自动**增推力；直接取模长即得，**额外补偿 = 双重补偿** |
| 姿态参考 | Gram–Schmidt 构造 `R_wb,ref`（无欧拉角）→ 四元数（分支法，`w ≥ 0`） |
| 平行退化 | `+ẑ_w` 特例使偏航**精确**；`−ẑ_w` 分支由 `θ ≤ θ_max` **不可达** |
| 饱和边界 | 四层分工 + **嵌套条件 `θ_max,outer ≤ θ_max,attitude`** + 六条禁止的错误分工 |
| 参数建议 | 键集**形态/单位/分类**（不落盘）；**增益单位 1/s²，不可照抄 D-051 比值惯例** |

**约束集的三条隐含裁决（据实标注，待确认）**

| 项 | 结论 |
|---|---|
| `P4-O-5` | 约束 ④ **排除**"扩展 D-052 为四段" ⇒ 采用"**新增外层编排**"、**D-052 无需修订** |
| `P4-O-3` | 约束 ⑥ ⇒ 外环抗饱和 = **条件积分 + 本地标志**（`AllocationFeedback` 不进外环） |
| `P4-O-4` | 属编排层，本文**未涉及** |

**新开放项（`P4-1-O-1…O-6`）**

| ID | 事项 |
|---|---|
| `P4-1-O-1` | 外环**看不到内层饱和**的缺口（无法做整链抗饱和） |
| `P4-1-O-2` | `x`/`y` 增益是否相等；是否用 `ψ̇_ref` 作前馈角速度 |
| **`P4-1-O-3`** | **零推力退化规则**（`ε_T` 取值；`F_z ≤ ε_T` 时保持竖直姿态） |
| `P4-1-O-4` | 推力饱和后是否"协同收缩倾角以保高度" |
| `P4-1-O-5` | 平行退化阈值 `ε_p` 与是否设迟滞 |
| `P4-1-O-6` | 倾角上界的**注入方式**（建议注入 `tilt_error_bound`，不改冻结接口） |

> **未关闭任何既有开放项**；本文新增 3 种外环饱和来源，**再次扩大**延期中的 `P3B3C-O-2` 范围。

> **停止点**：本轮**未写任何外环代码**（`controllers/position/*.py` = 0），**未填任何参数数值**。
> 下一步取决于负责人审核：先批准 §4–§7 数学并确认上述三条隐含裁决，
> 再裁决 `P4-1-O-1…O-6`，之后才进入 **Phase 4-2**（参数数值与 schema），**再之后**才是编码。

---

### 10.11 Phase 4-2 外环控制器数学设计（已冻结，已批准）

**Phase 4-2** = 外环**控制器**数学（负责人指令：完成外环控制器数学设计）。
交付 `docs/control/phase4_outer_controller_design.md`（D-058，**PROPOSED**）。
**纯数学**：不写代码、不改 config/schema、不改 D-033…D-057、不扩展 `ControllerPipeline`。

| 交付面 | 内容 |
|---|---|
| 架构 | `controllers/position` 含**两个入口**（承 **CF-7**）；**共享数学核心唯一实现**；二者**互斥使用** |
| 状态 | 严格区分**物理状态**（只读）与**控制器状态**（`ξ_z`/`ξ_xy`/步计数/标志）；`ξ` 单位 **m·s**；**无微分估计** |
| 时序 | `dt` **注入**（承 D-035）；八步全序；**`ξ(k)` 用、`ξ(k+1)` 存**（同 **CL-6**）；首周期**无特例分支**；`update` **纯函数** |
| 积分/饱和 | 竖直与水平**逐通道独立**冻结；积分输入为**位置误差**；模长投影（**数值保护**，非抗饱和机制） |
| 抗饱和 | **条件积分 + 冻结不清零**（同 **RC-AW4**）；记录**被拒的 back-calculation** 及两条理由与已知代价；**推力幅值饱和不冻结竖直积分** |
| **零推力退化** | 判决 `P4-1-O-3`：`F_z ≤ ε_F` ⇒ `b_ref_w = ẑ_w`、`T_cmd = 0`；**三选一记录**；（`ε_F` 为实现常量） |
| 参数建议 | 细化 4-1 §11.2 + 补 `dt` 键形态 + **对 `CL-4` 的措辞更正主张**（外环 `ki=0` 应合法） |
| **一致性证明** | ①公式级 16 行对应表（**无一条被改写**）②**两控制器相等** ③**倾角不变量**（含退化路径）④**竖直不受推力幅值饱和影响** ⑤**诚实标注未证边界** |

**本文判决的 4-1 开放项（待确认）**：`P4-1-O-3`（零推力规则）· `P4-1-O-5`（**并轨**到 `ε_F`）·
`P4-1-O-6`（注入 `theta_max`，不新增同义参数）。

**一处接口收紧（标注）**：`AltitudeReference` **须补必填 `yaw_ref_rad`**——4-1 §2.1 未列，
但 `OuterLoopCommand` 必含 `AttitudeReference`，缺失则只能假定 `ψ_ref = 0`，会**静默钉死**一个参考自由度。
**未修改** 4-1 文档。

**新开放项（`P4-2-O-1…O-9`）**

| ID | 事项 |
|---|---|
| `P4-2-O-1` | 外环**看不到内层饱和**的缺口（§5.6 限定其影响，不缓解） |
| `P4-2-O-2` | 水平增益是否**分轴**；是否用 `ψ̇_ref` 作前馈角速度 |
| `P4-2-O-3` | 推力饱和后是否"协同收缩倾角"（**已降级**为能力不足工况的取舍） |
| `P4-2-O-4` | `position_rate_hz` / `altitude_rate_hz` 的**落盘位置** |
| `P4-2-O-5` | 高度环 / 位置环的**模式切换**逻辑 |
| `P4-2-O-6` | 外环 `status()` **形状与字段名** |
| `P4-2-O-7` | 是否改用 `back-calculation`（已拒绝，登记为可选改进） |
| **`P4-2-O-8`** | `AltitudeReference` 是否**补必填 `yaw_ref_rad`** |
| **`P4-2-O-9`** | 外环 `ki_* = 0` 是否**允许**（对 `CL-4` 措辞更正的确认） |

> **未关闭任何既有非 4-1 开放项**；新增**条件积分窗口**与**退化路径**两个待测面，
> **再次扩大**延期中的 `P3B3C-O-2` 范围；新增 14 条建议验证条目待编号（`P3A-O-5` 同源）。

> **停止点**：本轮**未写任何外环代码**（`controllers/position/*.py` = 0），**未填任何参数数值**。
> 下一步取决于负责人审核：批准 §2–§8 控制器数学、确认 §0.1/§12.1 的判决项与 §8.1.1 的收紧，
> 裁决 `P4-2-O-1…O-9`，之后才进入 **Phase 4-3**（参数数值与 schema），**再之后**才是编码。

---

### 10.12 Phase 4-3 外环参数体系与装配设计（已冻结，已批准）

**Phase 4-3** = 外环**实现前**的参数体系与装配设计。
交付 `docs/control/phase4_parameter_assembly_design.md`（D-059，**PROPOSED**）。
**设计文档**：不写 controller 代码、不改 YAML、不进入实现、保持 `OuterLoopCommand`、
不修改 `ControllerPipeline`、`AllocationFeedback` 不进外环、不修改 Phase 3B 冻结内容。

**定位澄清**：产出**参数体系设计**（键/单位/量纲/分类/装配/校验），**不是参数落盘**。
落盘须改 `core/params/schema.py` 并提升 `schema_version`，且按 `CL-1`/D-045 先例会让
`control.altitude`/`position` **由可选变必填**——**指派给 Phase 4-4**。本文建议值**全部标注"未落盘"**。

| 交付面 | 内容 |
|---|---|
| 量纲 | `kp` = **1/s²**（≠ 速率环 1/s）、`kd` = 1/s、`ki` = 1/s²、`ξ` = **m·s** ⇒ 相乘**均得 m/s²** |
| `control.altitude` | `kp_altitude` / `kd_altitude` / (`ki_altitude` 或 `ratio_ki_altitude`) / `a_max_up_mps2` / `ratio_max_down_altitude` / `integral_limit_altitude_m` |
| `control.position` | `kp_position` / `kd_position` / (`ki_position` 或 `ratio_ki_position`) / `integral_limit_position_m` |
| **刻意不设键** | `max_thrust_N`（属 `control.limits`，D-049）· 最大倾角（属 `control.attitude`，D-043）· 水平加速度上界（**导出**） |
| 分类 | 增益与限幅**全为 CH**、**无 ST**；**收窄**：`max_thrust_N` **下界为 DV**（≥ `m·g/cos θ_max`） |
| 可行性 | `a_max_up` 能力上限 `29.42 m/s²` ⇒ 建议值 6× 余量；**水平约束是倾角**（`5.66187 m/s²`）**而非推力**（`T_max` 允许 75.52°） |
| 装配 | **唯一组合根** + **`θ_max` 单一来源**（同一 `AttitudeControlParams` 字段）+ **采样保持适配器**（不改管道） |

**关键裁决项**

| 项 | 结论 |
|---|---|
| **`ki` 方案** | **推荐方案 ②**（比值派生 `ki = ratio·kp`）⇒ `ki` 是**派生量** ⇒ `CL-4` 零增益校验**不适用** ⇒ 可表达纯 PD **且不触碰 Phase 3B** |
| `ratio_max_down ∈ (0,1]` | 由 `P4-FV9` 物理地板决定，**结构性**排除"永不生效的失效参数" |
| **`yaw_ref`（`P4-2-O-8`）** | **裁决：`AltitudeReference` 必须携带必填 `yaw_ref_rad`**；不同步水平字段 |
| **`P4-O-1`** | ✅ **关闭**：外环常量全部来自**既有**配置组，**无需**新增组 |
| 新增校验 | `a_max_up ≤ T_max/m − g`（`CL-5` 在**外环**的推广：限幅须**在下层能力之内**） |

**新开放项（`P4-3-O-1…O-3`）**

| ID | 事项 |
|---|---|
| `P4-3-O-1` | `integral_limit` 的**时间尺度依赖**（`ξ = ∫e dt`）；重定义 `ξ̃ = ξ/dt` 的备选 |
| `P4-3-O-2` | D-057 §2.1 的 `AltitudeReference` 行**漏列 `yaw_ref_rad`**，待同步（**未改** D-057） |
| `P4-3-O-3` | `integral_limit` 是否**分轴** |

**阶段划分**：**Phase 4-4** = 参数落盘 + schema 落地（**仍不写 controller**）→
**Phase 4-5** = 外环实现 → **Phase 4-6** = 外环验证。

> **停止点**：本轮**未写任何代码、未改任何 YAML**（`controllers/position/*.py` = 0；
> `control.altitude`/`position`/`max_thrust_N` 仍为 `null`）。
> 下一步取决于负责人审核：批准键集与量纲表、**择一 `ki` 方案**、确认分类与建议值、
> 确认 `P4-O-1` 关闭与 `yaw_ref` 裁决、裁决 `P4-3-O-1…O-3`，之后进入 **Phase 4-4**。

---

### 10.13 Phase 4-4 外环参数落盘与类型化支持（已交付，已批准）

**Phase 4-4** = 外环参数**落盘**与类型化支持。登记为 **D-060**（**ACCEPTED-PENDING-REVIEW**）。
**只做参数体系**：不实现 controller（`controllers/position/*.py` 仍为 **0**）、不改 Phase 3B 控制律、
不改 `ControllerPipeline`、保持 `OuterLoopCommand`、`AllocationFeedback` 不进外环。

| 交付面 | 内容 |
|---|---|
| schema | `AltitudeControlParams`（6 键）/ `PositionControlParams`（4 键）由空占位类 → **类型化数据类**；`schema_version` **2.3.0 → 2.4.0** |
| loader | 两组专用读取器 + 新增 **V15** 跨组校验；移除已死的 `_read_undesigned_control` / `_GroupT` / `Callable` |
| YAML | 两组填充；`limits.max_thrust_N` `null` → **`20.0`**（CH-22；下界 `m·g/cos θ_max = 11.32374 N` 为 **DV**） |
| 文档 | `parameter_management.md` 新增 **V15**；`phase4_interface_design.md` 的 `P4-I-2` 补 **`yaw_ref_rad` 必填**；`baseline_vehicle.md` 更新 schema 与哈希 |
| 测试 | `test_control_params.py` 新增 §11 共 **26 项**（89 → **117**）；全库 **538 → 566** |

**版本升级分析（ADDITIVE / 非破坏性）**

| 项 | 结论 |
|---|---|
| 既有键 | **无**重命名、**无**语义变更 |
| 新组必填性 | **仍可选**（`null` 合法，承 CL-1：外环已设计但**未实现**） |
| 2.3.0 文件 | **仍可装载** |
| 提升理由 | **键集增长**（`parameter_management.md` §4.2）——不是"仅改数值"那一款 |
| 与 2.3.0 对比 | 2.3.0 是**破坏性**（迁组 + 类型化 + `rate`/`attitude` 变必填）；2.4.0 **不是** |

**关键裁决与规则**

| 项 | 结论 |
|---|---|
| **`ki` 比值派生**（D-059 方案 ②） | 两组**不设** `ki_*` 键 ⇒ `CL-4`「`ki_*` 必须严格为正」**不适用** ⇒ **纯 PD 外环**可在**不改 Phase 3B** 前提下表达 |
| **下降侧比值** | `ratio_max_down_altitude ∈ (0,1]` ⇒ `a_max_down ≤ g` **结构性成立**（`P4-FV9` 物理地板） |
| **V15（新增）** | `a_max_up_mps2 ≤ max_thrust_N / m − g`；`CL-5` 从"必须为正"推广到"**必须可达**"；`g` **不硬编码**；`max_thrust_N = null` 时跳过 |
| **空组语义变更** | `{}` 由"空的不设计组"变为**硬错误**（缺全部增益）；**`null` 仍合法** |
| **不落盘的派生量** | `ki_*` · `a_max_down_mps2` · `a_max_horizontal_mps2`（避免双数据源） |

**关闭 / 遗留**

* ✅ **关闭 `P4-3-O-2`**（D-057 的 `AltitudeReference` 行漏列 `yaw_ref_rad`，已在 `P4-I-2` 补齐）。
* ⏳ **新登记 `P4-4-O-1`**：两组**是否改为必填**（按 D-045 先例）应在**外环实现**落地时裁决；
  本阶段不改，因外环尚不存在，强制必填会拒绝合法配置。

**验证**：`pytest` **566 passed** ｜ `ruff` 干净 ｜ `mypy` 40 文件 0 问题 ｜
ADR 表 `D-001…D-060` 完整、唯一、各 4 列，且**既有行逐字不变**。

> **停止点**：未写任何 controller 代码。下一步为 **Phase 4-5**（外环实现），待审核后进入。

---

### 10.14 Phase 4-6 外环闭环验证层（已交付，已批准）

**Phase 4-6** = 外环**闭环验证层**。登记为 **D-061**（**DELIVERED-PENDING-REVIEW**）。
文档：`docs/control/phase4b6_verification.md`。

| 交付 | 内容 |
|---|---|
| 验证入口 | `experiments/outer_loop_verification.py`：**组合**（非继承）`ClosedLoopVerification`，复用其验收用 RK4 与旋翼力矩复合；内环层**一行未改** |
| 测试 | `tests/physics/test_outer_loop_closed_loop.py` **28 项** |
| 覆盖 | 高度单轴释放 · 水平位置恢复 · 倾角约束 · 推力限制 · 零推力退化 · 完整链路恒等式 |

**实测关键数字**（冻结基线，`dt_outer = 0.05`、`dt_control = 0.01`、`dt_physics = 0.005`）

| 场景 | 结果 |
|---|---|
| 高度 1 m 阶跃 | 误差 `0.99875` → **`1.18e-05`**；倾角恒 0；水平轴 `< 1e-9` |
| 位置 3 m 阶跃 | 稳态误差 **`0.0085 m`**；**未激励轴 `< 1e-9`**；超调 ~19%；约 30 s 收敛 |
| 倾角饱和 | 恰为 **`30.000000°`**；`T = 11.323744 N = m·g/cos θ` |
| 推力饱和 | 基线**不可达**（`T_max = 16.98562 N < 20 N`），须注入更紧上界方可测 |

**三个实质发现**

1. **【缺陷，已修复，独立提交 `3f353a8`】** `build_reference_rotation` 对 `+x_w` 倾角给出含 **180° 偏航**的参考姿态，
   闭环表现为横向漂移最大 **`0.62 m`** → 修复后 **`~1e-15`**。原测试只断言正交 / `det` / `R·ẑ_b = b`，
   **全是必要条件**，故未捕获；回归守卫已补并已核实对旧实现失败。
2. **【未改动】** 基线**偏航权限**仅 **`0.196133 N·m`**，而 `torque_limit_body_Nm = 5.0`（**25.5×**）；
   偏航由**分配可行性**决定，较大指令触发 `AllocationFailure`。登记 `P4-6-O-1`。
3. **【只记录】** 位置环收敛缓慢（3 m 阶跃约 30 s 伴小幅振荡）。登记 `P4-6-O-2`。

> **范围声明**：本阶段结果 = **在列举工况上链路自洽且符合冻结设计**，**不是稳定性证明**
> （无 Lyapunov 函数、无吸引域、用验收用 RK4、被控对象为冻结基线）。

> **停止点**：待裁决 §5.1 的缺陷修复（接受或回退 `3f353a8`）与 `P4-6-O-1…O-5`。

---

### 10.15 Phase 4 已完成状态登记 + Phase 5-1 收口修复（已交付，已批准）

**Phase 5-1 收口修复**：仅处理已批准事项，**不进入 Phase 6**。

| 事项 | 处理 | 结果 |
|---|---|---|
| **`P5-O-1`** 控制器运行时依赖 `core.params` | 两处 import 移入 `if TYPE_CHECKING:` 守卫（模块均已 `from __future__ import annotations`，**零行为变化**） | ✅ **Closed** |
| **`P5-O-5`** Phase 4 冻结决策未登记进 ADR | 新增 **D-062**（**索引补录，非新裁决**）；并同步 §10.10–§10.14 标题状态 | ✅ **Closed** |
| **`P5-O-6`** `meta.pending_items` 过时 | 改动会变更**配置哈希**（受测试与 `baseline_vehicle.md` §4 锁定），超本轮授权 | ⏳ **Deferred** |

**`P5-O-1` 的修复证据**（实测）：`controllers/**` 中**运行时** `core.params` import **归零**；
`AttitudeControlParams` / `RateControlParams` 在运行期**不再存在于模块命名空间**，
而类型提示保留（`mypy` 47→48 文件 0 问题）。

> **一处如实说明**：修复后导入控制器**仍会**间接加载 `core.params`，路径是
> `controllers/rate` → `core.mixer` → `core/mixer/geometry.py` → `core.params`。
> 这是 **L2 对参数对象的合法向下依赖**（规则 A1 允许），**不是**控制器层的依赖，
> 也不在本轮授权范围（`core/**` 禁止修改）。控制器层自身的契约违反**已消除**。

**Phase 4 冻结状态登记（D-062 摘要）**：Phase 4 六轮（接口 D-056 · 数学 D-057 ·
控制器 D-058 · 参数与装配 D-059 · 参数落盘 D-060 · 闭环验证 D-061）**全部完成并冻结**；
Phase 4-5 实现交付物（`controllers/position/`）**据实补录**。

**验证**：`pytest` **652 passed** ｜ `ruff` 干净 ｜ `mypy` **48 文件 0 问题** ｜
`controllers` diff **仅限 import 结构** ｜ `configs/` 与 `core/`（含 mixer）**无修改**。

---

### 10.16 Phase 6-0 仿真架构设计（已交付，待审核）

**Phase 6-0** = 正式仿真架构设计。登记为 **D-063**（**DESIGN，待审核**）。
文档：[`simulation/phase6_simulation_architecture.md`](simulation/phase6_simulation_architecture.md)。
**只写设计、不写代码**：未创建任何 `simulation/*.py`（仅七个 `.gitkeep` 占位）；
未修改 `controllers` / `core` / mixer / `configs` / 参数 schema。

**最高优先级约定：`verification ≠ simulation`**

| | 验证层（已有） | 正式仿真层（本设计） |
|---|---|---|
| 层 / 位置 | **L5** `experiments/` | **L4** `simulation/` |
| 积分器 | 验证用 RK4（局部） | **独立实现**（D-054① 要求） |
| 推力来源 | 悬停 `m·g` / 外环输出 | `motors` 转子动态 → `core/motor` |
| 状态反馈 | **真值直通** | **经传感器模型** |
| 冻结 | D-053 / D-054 | **D-063** |

**三条不可逾越的界线**：① 验证层 RK4 **不得**提升/复制为正式积分器（强化 D-054①）；
② 验证层**不得**被正式仿真 import（反之可以，A5）；③ 两者结果**不可互相替代**。

> **为何必须分开**：验证层的价值来自其**独立性**。若正式仿真复用它，两者共享实现，
> **同一缺陷会在两处同时成立**——这正是 Phase 4-5 的 180° 偏航缺陷只在 Phase 4-6
> 独立闭环中被发现的反面教训。

**`simulation/` 七模块**：`runner` · `scheduler` · `integrator` · `dynamics` ·
`motors` · `sensors` · `environment`。每个模块的**职责/输入/输出/持有状态/参数来源/禁止依赖**
见设计文档 §3。

**依赖方向**：`simulation/` 可依赖 `core/**` 与 `controllers/**`（**A1 允许**，L4 在 L3 **之上**）；
**`controllers/` 不得依赖 `simulation/`**（A1/A2）。
`scheduler` **调用** `controllers`，但 `controllers` **不 import** 它——**"被调用"≠"被依赖"**。

**防重复实现**：`core/dynamics` 拥有**方程**、`simulation/dynamics` 只拥有**聚合**；
`core/motor` 拥有**准静态映射**、`simulation/motors` 只拥有**转子动态**。

**V1 模型边界**：刚体 + 重力 + **准静态电机**（滞后可选、**默认关**，因 **CF-9**）+ 理想传感器
（噪声可选、**默认 0**）。**明确不含**气动 / 地效 / 风 / 估计器。
**为何只采用刚体模型**（五条论证见设计文档 §6.2）：新模型引入当前验证体系无法覆盖的未验证面、
须先在同模型上复现设计行为、气动参数不存在且需 ADR、与 A-05/A-06/A-07/A-12 一致、扩展为加法而非重写。

**时间模型**：**仿真时钟是唯一时间源**，**禁止读墙钟**；三速率关系须**装配期硬校验、响亮失败**。

**V1 诚实定位**：`estimator: ideal` 意为**当前无估计器** ⇒ V1 是"**理想传感器 + 可选噪声**"，
**不是**"有估计器"；**估计器仍未实现**。

**新开放项 `P6-0-O-1…O-6`**：`dt_sensor_s` 参数载体 · 转子滞时常数载体 ·
"`n_cmd` 开方分工"口径 · 估计器缺失须显式登记 · `environment/` 扰动注入接口 ·
`simulation/dynamics` 是否持有时变状态。

**兼容性**：设计文档 §11 逐条核对 A1/A2/A5/A6/A7/A8、CF-9、CF-11/D-022、D-035、D-052、
D-053、D-054①、D-056…D-062、SEP/V 规则与 `forbid_wall_clock`——**不要求改动任何一条**。

> **停止点**：本阶段**未写任何代码**。下一步为 **Phase 6 实现**（按设计文档 §10 边界），待审核后进入。

---

### 10.17 Phase 6-5 D-064 Controller Observation Boundary（已批准）

**D-064 已批准并冻结**。正式控制观测边界采用四字段最小契约：
`ControllerObservation{state, timestamp, validity, source}`。

- `state` 可采用与 `QuadState` 相同的数值结构，但 **controller observation 与 plant truth
  不是同一语义对象**；默认正式仿真禁止真值直通 controller。
- `source` 必须显式区分来源，仅用于 provenance、logging、实验分类与测试，不得成为控制律分支。
- `validity` 表示当前完整 controller 所需状态的整体可用性；provider 生命周期由独立的
  `ObservationProviderStatus` 管理。
- Observation 保存仿真 `timestamp`；`age` / `stale` 由 scheduler/control boundary 根据
  `SimulationClock` 派生，stale threshold 不进入 observation。
- 共享契约位置批准为 `core/contracts/observation.py`，但本次仅登记 ADR，**未创建该文件**。
- `IDEAL_BENCHMARK` 仅允许作为显式、可追溯的实验模式，**不得作为 production observation
  source 或默认来源**。
- 当前 `ControllerPipeline` 保持不变；未来采用 adapter 或修改接口须另行裁决。

**未授权内容**：本次不实现 observation/provider/estimator，不修改 controller，不进入 D-065，
也不授权 Phase 6-5-d 闭环接线。

---

### 10.18 Phase 6-5 D-065 AllocationFailure Actuator Policy Boundary（已批准）

**D-065 已批准并冻结**独立策略边界：

```text
AllocationResult | AllocationFailure
    ↓
ActuatorPolicy
    ↓
ActuatorDecision
    ↓
Plant
```

- `ActuatorPolicy` 不属于 controller、mixer、motor 或 runner；未来 runner 只能装配和调用它，
  不能拥有或隐藏策略。
- `ActuatorDecision` 是未来正式契约，字段语义冻结为 actuator command、decision status、
  failure reason 与 simulation timestamp/context。
- controller saturation、`AllocationFailure`、motor state limiting、physical limitation
  必须分别记录，禁止合并为单一 fault flag。
- first failure、repeated failure、recovery、reset 与 logging 属 `ActuatorPolicy` 生命周期范围。
- V1 failure action **延期**：hold previous command、zero command、reject step 与 terminate
  simulation 均不是当前默认行为。

**未授权内容**：本次不实现 `ActuatorPolicy` / `ActuatorDecision`，不修改任何代码或配置，
不选择 fallback，也不进入 Phase 6-5-d。

---

## 11. 与旧版项目的关系

* 本项目为**全新重构**，不复用旧 QuadControl 项目的任何代码。
* 旧版仅作为**经验参考**（哪些方向曾遇阻、哪些验证曾缺失），不作为实现来源。
* 约束：**不修改旧项目、不引用旧代码**。如需借鉴某个公式，必须在本项目内重新推导
  并补上对应的对称性/单元验证。

---

## 12. Phase 2 实现澄清 (Implementation Clarifications)

Phase 2 实现过程中遇到三处**规范歧义**。三处都没有被静默绕过：每一处都在实现模块的
文档字符串中显式记录，并在此汇总，供负责人复核。

| 编号 | 问题 | 处理 | 位置 |
|---|---|---|---|
| **CL-1** | **V1 的作用域**：V1 说"`null` 即硬错误"，但 Phase 1 冻结的 schema 把控制增益、IMU 噪声等字段类型声明为**可选**（`X \| None`）。两者字面冲突 | V1 只对 **schema 中声明为必需**的字段强制；类型为可选的字段允许为 `None`。理由：可选性在 Phase 1 的 dataclass 中**已经冻结**，故这不是重新解释 V1，而是按既有冻结执行；且"尚无控制器"用 `None` 表示比填入占位增益更诚实 | `core/params/loader.py` |
| **CL-2** | **V11 不可机械检验**：原文"键后缀与数值量级一致"无法直接编码 | V11 具体化为两个**真实的量纲/物理自洽检验**：(a) `kQ/kT` 量纲为长度，须落在 `[1e-4, 10] m`（否则几乎必然是单位错误：rad/s vs RPM、N vs kgf）；(b) 参数集必须描述**能悬停**的飞行器——公式 M-15 的悬停指令须落在指令界内、`omega_hover` 须落在 `[omega_min, omega_max]` 内。两者报 `ParamConsistencyError` | `core/params/loader.py` |
| **CL-3** | **分配器的浮点比较**：`w → n0 → w` 往返的舍入（相对 ~1e-9）会让"应当恰为 0"的分量变成 `-1e-11`，从而被判为 `NEGATIVE_COMPONENT`；且缩放后的输出会残留 `-7.8e-11`，**违反分配器自己的契约**（`n ∈ 𝒩`）并使 `core.motor` 直接报错 | ① 与可行盒的比较使用显式常量 `ALLOCATION_TOLERANCE_RADPS2`；② **成功路径**把落在容差内的分量吸附到边界上，使每个 `AllocationResult` **严格**满足 `n ∈ [omega_min², ω_max²]`。**这不是 FB-1 禁止的 clip**：被禁止的是"用逐分量截断去修复不可修复的请求"；此处请求已由 SA-3 缩放修复，仅去除舍入残差，改动量 ≤ 1e-9 (rad/s)²（真实转速下约 5e-13 rad/s），且**永远不会**把不可实现的请求变成成功 | `core/mixer/allocation.py` |

> **CL-3 的重要性**：它是**跨模块契约缺陷**，只在"分配器输出 → 电机模型"的集成点才
> 会暴露。已补 `test_allocate__success_output__is_accepted_by_the_motor_model` 作为
> 回归保护。
