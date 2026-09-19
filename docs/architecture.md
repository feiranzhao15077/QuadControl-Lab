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
│                          controllers/position/                        │
│      闭环控制律（最内环 → 最外环）                                       │
├──────────────────────────────────────────────────────────────────────┤
│  L2  执行机构层          core/motor/   core/mixer/                    │
│      电机转速↔推力/扭矩、期望力矩↔各旋翼指令（控制分配）                     │
├──────────────────────────────────────────────────────────────────────┤
│  L1  物理内核层          core/dynamics/   core/state/                 │
│      刚体动力学、状态容器与坐标系变换、状态估计接口                          │
├──────────────────────────────────────────────────────────────────────┤
│  L0  参数层              configs/quad_params.yaml                     │
│      唯一物理参数来源（注意：YAML 不是代码，L0 不被任何模块"依赖"，          │
│      而是通过统一装载接口注入）                                           │
└──────────────────────────────────────────────────────────────────────┘
         横向支撑:  tests/  (unit · physics · regression)   docs/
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

> A6 的落地方式：装载发生在**入口处**（`experiments/` 或测试夹具），而后逐层以
> 显式参数对象传递。这样单测无需触碰文件系统。

---

## 3. 目录 ↔ 模块职责映射

| 路径 | 层 | 职责 | 明确**不做**的事 |
|---|---|---|---|
| `configs/quad_params.yaml` | L0 | 唯一物理参数来源 | 不放数值方法参数（见 O-2） |
| `core/state/` | L1 | 状态容器、坐标系/四元数变换、状态校验、状态估计**接口** | 不做积分，不做控制，不做传感器噪声模型 |
| `core/dynamics/` | L1 | 四旋翼刚体动力学：由 `(状态, 总推力, 机体力矩, 扰动力/力矩)` 计算状态导数 | 不决定推力如何产生（那是 motor/mixer），不做积分 |
| `core/motor/` | L2 | 电机+桨模型：指令/转速 → 推力与反扭矩（含饱和、一阶滞后可选） | 不做控制分配，不做姿态解算 |
| `core/mixer/` | L2 | 控制分配：期望合力/合力矩 → 各旋翼指令或转速 | 不建模电机动态，不做饱和以外的控制器逻辑 |
| `controllers/rate/` | L3 | 角速率环 → 机体力矩指令 | 不直接产生旋翼指令（交给 mixer） |
| `controllers/attitude/` | L3 | 姿态环 → 角速率参考 | 不使用欧拉角作为内部状态 |
| `controllers/position/` | L3 | 3D 位置环 → 推力 + 姿态参考（级联） | 不做状态估计；高度环归属见 O-5 |
| `simulation/integrator/` | L4 | 定步长/变步长积分器，纯步进函数 | 不含任何四旋翼物理假设 |
| `simulation/environment/` | L4 | 重力、风/扰动、地面效应、传感器噪声注入 | 不修改参数文件 |
| `experiments/` | L5 | 场景编排、批量参数扫描、指标计算、产物写出 | 不实现控制律或物理模型 |
| `results/` | L5 | 实验产物目录（图、数据、指标） | 不作为输入被代码读取 |
| `tests/unit/` | 横向 | 数学原语与模块级正确性 | 不做闭环实验 |
| `tests/physics/` | 横向 | 物理不变量与对称性验证 | 不做性能指标评估 |
| `tests/regression/` | 横向 | 基线回归（黄金数据比对） | 不替代单元测试 |

> **注意：** 目录结构已经包含 `core/`、`controllers/` 等 Python 包位置，但 **Phase 0
> 不创建任何 `__init__.py` 或模块文件**。这些目录目前仅由 `.gitkeep` 占位。

---

## 4. 模块关系图 (Module Relations)

```mermaid
graph TD
    CFG["configs/quad_params.yaml<br/>(L0 唯一参数源)"]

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
        POS["controllers/position<br/>3D 位置环"]
    end

    subgraph L4["L4 仿真运行"]
        INT["simulation/integrator<br/>积分器"]
        ENV["simulation/environment<br/>重力·风·扰动·噪声"]
    end

    EXP["experiments<br/>场景编排与指标"]

    CFG -. 装载注入 .-> STATE
    CFG -. 装载注入 .-> DYN
    CFG -. 装载注入 .-> MOTOR
    CFG -. 装载注入 .-> MIXER
    CFG -. 装载注入 .-> RATE
    CFG -. 装载注入 .-> ATT
    CFG -. 装载注入 .-> POS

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

**说明：** 图中"装载注入"是**数据**流，不是 import 依赖（符合规则 A6）。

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
               │  → T_i, Q_i (含饱和与滞后)                    │         │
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
| F6 | 状态归一化（四元数单位化）在 `core/state` 中集中处理，**禁止**各模块各自实现 |

### 5.3 一次实验的数据流

```
实验配置(场景 + 参数集)  →  闭环仿真时间序列  →  指标计算  →  results/ 产物
        ▲                          ▲                              │
        └──── 参数哈希 / 代码版本 ───┴────────────── 实验记录 ◀──────┘
```

---

## 6. 接口契约 (DRAFT — 待冻结)

> ⚠️ 以下为**草案**。Phase 0 不实现它们；Phase 1 开始时由负责人确认或修改。

### 6.1 状态向量（草案，见 O-6）

建议的**最小状态**，全部在冻结的坐标系下定义：

| 分量 | 含义 | 维数 | 坐标系 |
|---|---|---|---|
| `p` | 位置 | 3 | World ENU |
| `v` | 线速度 | 3 | World ENU |
| `q_wb` | 姿态四元数 `[w,x,y,z]` | 4 | body → world |
| `ω_b` | 角速度 | 3 | Body FLU |
| `ω_rotor` | 各旋翼转速（执行机构状态） | N_rotor | Body（标量） |

* 12 维刚体状态与执行机构状态**分离建模**（电机动态不是刚体状态的一部分）。
* 欧拉角、机体线速度 `v_b`、世界系角速度 `ω_w` 均为**派生量**，不进入状态向量。

### 6.2 函数签名草案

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

* 一律**显式传入** `params`，不使用全局配置（对应规则 A6）。
* 一律使用**关键字参数**传递带单位的量，避免位置参数写错顺序。

### 6.3 状态估计接口（Phase 5 目标）

`core/state/` 暴露一个**估计器协议**（输入测量、输出状态估计），
v1 提供"理想状态直通"实现，使控制闭环在无估计器时也能运行。

---

## 7. 数值策略 (Numerical Strategy)

| 项目 | 约定 |
|---|---|
| 浮点类型 | `float64`（禁止默认 `float32` 累积误差） |
| 单位 | SI，角度弧度 |
| 积分器 | 至少提供定步长 RK4；是否提供变步长见 O-2 |
| 步长 | 由实验配置指定，**不得**写在动力学代码里 |
| 四元数归一化 | 每步后归一化，并记录归一化前模长以监控数值漂移 |
| 奇异性 | 核心不使用欧拉角 |
| 随机性 | 所有随机源必须显式传入种子；禁止使用全局随机状态 |
| 时间 | 仿真时间由步数 × 步长决定，**禁止**使用墙钟时间影响结果 |

---

## 8. 阶段路线图 (Phased Roadmap)

| Phase | 名称 | 交付物 | 对应目标 |
|---|---|---|---|
| **0** | **Architecture Initialization（当前）** | 目录、坐标冻结、参数规范、架构与验证计划文档、README、首次 commit | 工程骨架 |
| 1 | Physics Core | `core/state`、`core/dynamics` + 数学/对称性验证；参数装载器 | ① 刚体动力学 |
| 2 | Actuation & Rate/Attitude Control | `core/motor`、`core/mixer`、`controllers/rate`、`controllers/attitude` | ②③ |
| 3 | Altitude Control | 高度环（归属见 O-5） | ④ |
| 4 | 3D Position Control | `controllers/position` 级联 | ⑤ |
| 5 | State Estimation Interface | 估计器协议 + 理想/滤波实现 | ⑥ |
| 6 | Verification & Experiments | `experiments/` 场景、`tests/regression/` 基线、指标与图表 | ⑦ 展示材料 |

> **Phase 0 明确不做：** 动力学代码、控制算法、PID、实验程序、任何 `__init__.py`
> 或可执行模块。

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

---

## 10. 开放问题 (Open Items — 需负责人裁决)

> 这些是本助手在 Phase 0 中**发现但无权决定**的设计空缺。文档中已就每项给出
> 倾向性建议，但**未**在代码或配置中落地。

| ID | 问题 | 建议 | 影响 |
|---|---|---|---|
| **O-1** | 参数装载器的落盘位置（目录结构中无 `core/params/`） | 新增 `core/params/`，或置于 `core/state/` 之外的独立包 | Phase 1 入口 |
| **O-2** | 仿真数值配置放哪里 | 另建 `configs/sim_params.yaml`，与物理参数分离 | 积分器实现 |
| **O-3** | 控制增益是否与物理参数同文件 | 保持同文件独立 `control:` 分组 | 参数管理 |
| **O-4** | 机架布局（X / + / 自定义）与旋翼 `id`、`spin` 编号规则 | Phase 1 由负责人冻结 | motor/mixer |
| **O-5** | **高度控制器的归属目录缺失**：目录结构中 `controllers/` 只有 `attitude`/`rate`/`position`，但长期目标 ④ 明确要求"高度控制" | 新增 `controllers/altitude/`，或并入 `controllers/position/` 作为分层 | 目标 ④ 的落点 |
| **O-6** | 状态向量的正式布局与执行机构状态是否分离 | 采用 §6.1 草案 | 全部模块接口 |
| **O-7** | `results/` 的产物格式与命名（CSV / NPZ / 图 / 指标 JSON）及是否纳入 Git | 数据产物 gitignore，仅提交图表与指标 | 展示与复现 |
| **O-8** | 包管理 / 依赖 / 测试框架（`pyproject.toml`? `pytest`?） | Phase 1 引入 `pyproject.toml` + `pytest` | 工程化 |
| **O-9** | 开源许可证（README 需声明，但选证属法律决策） | 由负责人选择（如 MIT / Apache-2.0） | GitHub 展示、导师材料 |
| **O-10** | CI（GitHub Actions）是否纳入，以及"参数污染检查"是否作为门禁 | 建议 Phase 1 引入 | 验证体系 |

---

## 11. 与旧版项目的关系

* 本项目为**全新重构**，不复用旧 QuadControl 项目的任何代码。
* 旧版仅作为**经验参考**（哪些方向曾遇阻、哪些验证曾缺失），不作为实现来源。
* 约束：**不修改旧项目、不引用旧代码**。如需借鉴某个公式，必须在本项目内重新推导
  并补上对应的对称性/单元验证。
