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
| **2.6** | **Baseline Physical Configuration Freeze（当前）** | `docs/reference/baseline_vehicle.md` 基准参数表 + 全推导 + 复现哈希；`quad_params.yaml` 基准值冻结（CF-15 / D-031）；`tests/unit/test_baseline_config.py` 把推导与标注变为可执行约束 | ✅ 本阶段交付 |
| 3 | Inner Loops | `controllers/rate`、`controllers/attitude`（含 **anti-windup 接口**，D-028） | 建议 |
| 4 | Altitude & Position Control | `controllers/position`（含高度环，CF-7） | 建议 |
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
| **N-13** | 增益与限幅（`control.*`） | **仍为 `null`**（Phase 3）；它们是调参结果而非飞行器属性 | Phase 3 |
| **N-7** | 参考/指令向量定义（SD-1）、`SimulationParams` 装载归属（P-1） | 未定；SD-1 属 Phase 3 控制层 | 接口层 |
| **N-12** | anti-windup 接口的正式签名（`mixer_model.md` MI-8） | 语义已冻结（`allocation_ok: bool`），签名待 Phase 3 | 控制器 ↔ 分配器接口 |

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
