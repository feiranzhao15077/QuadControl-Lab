# Phase 6 Codex 交接报告（Handoff Report）

> **用途**：把 QuadControl-Lab-v2 的当前状态、已冻结架构、Phase 6 实现目标与工作纪律，
> 完整移交给 Codex 进行后续工程实现。
> **生成时间点**：`HEAD = 8a6557e`（Phase 6-1 骨架），工作树**干净**。
> **本文件是交接文件，不改变任何冻结项**；其中所有事实均在生成时**实测**（命令与输出见 §11）。

---

## 0. 一句话现状

控制链**已完整并冻结**：外环 → 管道 → 姿态环 → 速率环 → 分配 → 电机 → 动力学 → 状态。
`simulation/`（正式仿真层）**刚建立骨架**（接口与数据结构，**零物理实现**）。
Codex 的任务是**填充 `simulation/` 的物理内容**，而**不是**动控制层。

```
   已完成                                             待实现（Phase 6-2 … 6-6）
┌──────────────────────────────────┐        ┌────────────────────────────────────┐
│ core/        物理内核（冻结）      │        │ simulation/  正式仿真层（骨架已建） │
│ controllers/ 控制链（冻结）        │  ◀───  │   dynamics / motors / sensors      │
│ experiments/ 验证层（冻结）        │  可调用 │   integrator / scheduler / runner  │
│ configs/     参数（冻结）          │        │   ↑ 填充物理，不改上层             │
└──────────────────────────────────┘        └────────────────────────────────────┘
```

---

## 1. 项目当前状态

### 1.1 阶段完成情况

| 阶段 | 内容 | 状态 |
|---|---|---|
| Phase 1 | 数学基础冻结（`docs/theory/`） | ✅ 完成 |
| Phase 2 / 2.5 / 2.6 | `core/` 物理内核 + 基准配置冻结 | ✅ 完成 |
| Phase 3A | 姿态控制接口设计（AC-*） | ✅ 完成 |
| Phase 3B | 速率环 · 姿态环 · `ControllerPipeline` | ✅ 完成 |
| Phase 3C | 内环最小闭环验证层 | ✅ 完成 |
| Phase 4（多轮） | 外环接口 / 数学 / 参数 / 实现 / 闭环验证 | ✅ 完成 |
| **Phase 5** | 架构审计 · 验证矩阵 · 开放项收敛 | ✅ 完成 |
| **Phase 5-1** | **收口修复**（`TYPE_CHECKING` 守卫 + D-062） | ✅ **已收口** |
| **Phase 6-0** | **仿真架构设计**（D-063） | ✅ **完成** |
| **Phase 6-1** | **`simulation/` 接口骨架** | ✅ **完成**（`HEAD`） |
| **Phase 6-2 … 6-6** | **物理实现** | ⏳ **Codex 的任务** |

> **注意**：原路线图里的 "Phase 5 = 状态估计接口" **没有发生**。实际 Phase 5 是审计与收敛。
> **估计器（EKF 等）至今未实现**，参见 §8 `P6-0-O-4`。

### 1.2 当前 HEAD

| 项 | 值 |
|---|---|
| 分支 | `main` |
| **HEAD** | **`8a6557e`** `feat(simulation): scaffold the formal simulation layer (Phase 6-1)` |
| 完整 SHA | `8a6557eff58b73e0dc56b4653ed2dc95391ce069` |
| 提交总数（main） | **36** |
| 工作树 | **干净**（无未提交改动） |
| ADR 范围 | **`D-001` … `D-063`**（63 条，无缺号、无重复） |

**最近提交（用于定位历史）**

```
8a6557e  feat(simulation): scaffold the formal simulation layer (Phase 6-1)
9276ccd  docs(simulation): freeze the formal simulation architecture (Phase 6-0 / D-063)
688c5ec  fix(controllers): guard the core.params type imports behind TYPE_CHECKING (Phase 5-1)
457571c  docs: Phase 5 architecture audit, verification matrix and open-item consolidation
ccfe947  test(experiments): add the outer-loop closed-loop verification layer (Phase 4-6 / D-061)
3f353a8  fix(controllers): correct a 180 degree yaw error in the attitude reference construction
ad5448a  feat(controllers): implement the outer loop - AltitudeController and PositionController
1ef1e79  feat(params): land the outer-loop parameter groups (schema 2.4.0) - Phase 4-4 / D-060
```

> **上一轮"人类已显式审核通过"的交付点**是 **`ccfe947`（Phase 4-6）**。
> `457571c`、`688c5ec`、`9276ccd`、`8a6557e` 均已交付但**尚待人类复核**。
> Codex 改动前若需一个"干净基线"，请以 `ccfe947` 为参照，或直接以 `8a6557e` 为当前工作基线。

### 1.3 关键目录状态

| 目录 | `.py` 文件 | 状态 | 说明 |
|---|---|---|---|
| `core/` | 16 | ✅ 完成，**冻结** | `params` · `state` · `dynamics` · `motor` · `mixer` |
| `controllers/` | 13 | ✅ 完成，**冻结** | `reference.py` · `pipeline.py` · `rate/` · `attitude/` · `position/` |
| `experiments/` | 3 | ✅ 完成，**冻结** | 验证层（L5）：内环闭环 + 全链路闭环 |
| `simulation/` | 16 | 🟡 **骨架已建，物理未实现** | 见 §3 / §4 |
| `tests/` | 20 | ✅ 699 项通过 | `unit/` · `physics/` · `regression/`（空） |
| `configs/` | — | ✅ 完成，**冻结** | 见 §1.4 |
| `results/` | — | 空 | Phase 6 产物目录 |

`simulation/` 当前文件清单（**全部为接口/数据结构/机制，无物理**）：

```
simulation/__init__.py
simulation/clock.py                    ← 仿真时钟（唯一时间源）
simulation/integrator/{__init__,model}.py
simulation/dynamics/{__init__,model}.py
simulation/motors/{__init__,model}.py
simulation/sensors/{__init__,model}.py
simulation/environment/{__init__,model}.py
simulation/scheduler/{__init__,model}.py
simulation/runner/{__init__,model}.py
```

### 1.4 测试数量

```
$ python -m pytest -q
699 passed
```

| 标记 | 数量 |
|---|---|
| `unit` | **565** |
| `physics` | **134** |
| `regression` | **0**（`tests/regression/` 为空，Phase 6 建立） |
| **合计** | **699** |

**逐文件收集数**

| 文件 | 数量 |
|---|---|
| `unit/test_control_params.py` | 117 |
| `unit/test_params_loader.py` | 73 |
| `unit/test_attitude_controller.py` | 59 |
| `unit/test_position_controller.py` | 58 |
| `unit/test_motor.py` | 32 |
| `unit/test_state.py` | 28 |
| `unit/test_quaternion.py` | 26 |
| `unit/test_baseline_config.py` | 43 |
| `unit/test_rate_controller.py` | 43 |
| `unit/test_controller_pipeline.py` | 39 |
| **`unit/test_simulation_skeleton.py`** | **47** ← Phase 6-1 新增 |
| `physics/test_mixer_allocation.py` | 49 |
| `physics/test_outer_loop_closed_loop.py` | 28 |
| `physics/test_rigid_body_dynamics.py` | 24 |
| `physics/test_closed_loop_attitude.py` | 20 |
| `physics/test_attitude_invariants.py` | 13 |

### 1.5 配置（参数）状态

| 文件 | `schema_version` | `status` | `baseline_id` | SHA-256 |
|---|---|---|---|---|
| `configs/quad_params.yaml` | **2.4.0** | `confirmed` | （物理文件无此键） | `c479b5efb961eb0669dd96bf542b37bf04cf40458797c828f7f244bd8b02ee28` |
| `configs/simulation_params.yaml` | 1.0.0 | `baseline` | **`sim-baseline-1`** | `496812f44f18863643916c0a5d11fff48d77de5d0f3eef2a7b6ce7dd254c71df` |

**控制组全部已填充**：`control.rate`(14) · `control.attitude`(5) · `control.altitude`(6) ·
`control.position`(4) · `control.limits`(1)。

**传感器参数已存在，无需新增**（当前全为 0 ⇒ 理想传感器）：

```yaml
estimation:
  imu_accel_noise_std_mps2: 0.0
  imu_gyro_noise_std_radps: 0.0
  imu_bias_random_walk: 0.0
  estimator: ideal          # ← 表示"没有估计器"，不是"有估计器"
```

> ⚠️ **改 `simulation_params.yaml` 的任何数值必须按 SEP-3 提升 `baseline_id`**（现为 `sim-baseline-1`）。

---

## 2. 已冻结架构（**不可违反**）

> 完整规则见 `docs/architecture.md` §2（**A1…A8**）；本文只列 Codex 最需要遵守的四组。

### 2.1 控制器边界

| 规则 | 内容 | 依据 |
|---|---|---|
| ✅ **`simulation/` 可以调用 `controllers/`** | L4 在 L3 **之上**（`L5 → L4 → L3 → L2 → L1`），向下调用是允许的 | **A1** |
| 🚫 **`controllers/` 不得 import `simulation/`** | 反向依赖**禁止**。已实测：**0 违反** | **A1 / A2** |
| 🔑 **"被调用" ≠ "被依赖"** | `scheduler` **调用**控制器；控制器**不 import** `scheduler`。调用经由**注入的回调**，使方向在代码中可见 | D-063 §3 |

### 2.2 验证层边界：**`experiments` ≠ `simulation`**

| 项 | 验证层 `experiments/`（**L5**） | 正式仿真层 `simulation/`（**L4**） |
|---|---|---|
| 目的 | 证明冻结设计在**列举工况**上自洽 | 产生**可复现**的仿真结果 |
| 积分器 | **验证用 RK4**（局部） | **正式积分器（独立实现）** |
| 推力来源 | 悬停 `m·g` / 外环输出 | `motors` 转子动态 → `core/motor` |
| 状态反馈 | **真值直通** | **经传感器模型** |
| 时钟 | 步序号 × `dt` | **仿真时钟** |

**三条不可逾越的界线**（**D-063**）：

1. 🚫 **验证层 RK4 不得提升或复制为正式积分器** —— 强化 **D-054① / `P3B3C-O-1`**。
2. 🚫 **验证层不得被正式仿真层 import**（反之可以，A5）。已实测：**0 违反**。
3. 🚫 **两者结果不可互相替代**：验证输出**不是**仿真结果；仿真输出**不构成**对冻结设计的证明。

> **为什么必须分开**：验证层的价值**就是它的独立性**——它用**另一条路径**检错。
> 若正式仿真复用它，两者共享实现 ⇒ **同一缺陷在两处同时成立**。
> **这不是理论**：Phase 4-5 的 **180° 偏航缺陷**通过了全部单元测试，
> **只在 Phase 4-6 的独立闭环**中被发现（见 §10.1）。

### 2.3 参数边界

| 规则 | 内容 | 依据 |
|---|---|---|
| ✅ **控制器只接受"已注入"的参数对象** | 增益/限幅以数据类实例传入 | **D-038 / A6** |
| 🚫 **控制器不读配置文件** | `controllers/**` **不得**有文件 I/O | **A7 / D-038** |
| 🚫 **控制器不得 import `core.params`（运行期）** | 类型仅可经 `if TYPE_CHECKING:` 引入；已在 Phase 5-1 修复并冻结 | **D-038 / AT-3 / AT-41 / `P5-O-1`** |
| ✅ **只有 `core/params/` 允许接触文件系统** | 其他模块一律接收参数对象 | **A7** |
| 🚫 **不硬编码控制值** | 参数字面量不得出现在参数层 | `parameter_management.md` §3 |

### 2.4 其他仍然生效的规则

| 规则 | 内容 |
|---|---|
| **A3** | 禁止循环依赖 |
| **A4** | 控制器只依赖 `core/state` 接口，不得依赖 `core/dynamics` 积分细节 |
| **A5** | `tests/` 与 `experiments/` 可依赖任何层；**生产代码不得 import 它们** |
| **A8** | `core/params/` 是叶子模块 |
| **`forbid_wall_clock`** | 仿真时间 = `step_index × dt`；**任何模块不得读墙钟** |
| **`AllocationFeedback`** | **唯一**消费者是速率环（**D-034**）；外环**不得**消费 |
| **失败不修复** | 分配失败**记录并继续**，不隐藏、不 clip、不自动终止（AS-4 / NF-1 / FB-4） |

---

## 3. Phase 6 实现目标

**总目标**：把 `simulation/` 从**骨架**填充为**可运行的正式仿真层**，
使该链路能够端到端运行并产生可复现结果：

```
scheduler → sensors → ControllerPipeline → Wrench → mixer → motors → core/motor
          → dynamics(聚合) → core/dynamics → integrator → state ↺
```

| 模块 | 目标 | 当前 |
|---|---|---|
| `simulation/dynamics` | 力/力矩**聚合** → 调用冻结方程得状态导数 | 仅 `AggregatedWrench` + 协议 |
| `simulation/motors` | `n_cmd → ω → 推力/力矩`，含一阶滞后与饱和 | 仅数据类 + 协议 |
| `simulation/sensors` | 真值 → IMU 测量（偏置 + 噪声） | 仅 `ImuMeasurement` + 理想实现 |
| `simulation/integrator` | **正式积分器**（RK4 等），**独立实现** | 仅显式欧拉 + 协议 |
| `simulation/scheduler` | 三速率仲裁与固定步序 | ✅ **机制已完成** |
| `simulation/runner` | 装配 + 日志 + provenance | ✅ 基本完成（装配待接真实层） |

**同义目标**：让"**验证 ≠ 仿真**"从文档变成**可运行的现实**——
即在**同一条控制链**上，用**传感器 + 正式积分器 + 转子动态**跑出与验证层**可比但独立**的结果。

---

## 4. 每个模块职责（输入 / 输出 / 允许依赖 / 禁止依赖）

> 表格为**契约**。`A1` 表示"沿 L5→L4→L3→L2→L1 向下"，是本项目唯一允许的依赖方向。

| 模块 | 输入 | 输出 | ✅ 允许依赖 | 🚫 禁止依赖 |
|---|---|---|---|---|
| **`simulation/clock.py`** | 三个周期 + 时长（注入数值） | `SimulationStep`（`step_index`/`time_s`/`dt`） | 标准库 | 任何上层；**墙钟** |
| **`simulation/integrator/`** | `DerivativeFn`（可调用）+ 状态向量 + `dt` | `IntegratorStepResult`（新状态 + 四元数漂移） | 标准库、`numpy` | **任何四旋翼物理假设**；`core.dynamics`；`controllers`；`experiments` |
| **`simulation/dynamics/`** | `QuadState` + `AggregatedWrench` | 状态导数（`core.dynamics.StateDerivative`） | `core/state`、`core/params`、`core/dynamics`（**调用**） | **`controllers`**；**`experiments`**；**不得重写方程** |
| **`simulation/motors/`** | `RotorCommand`（`n=ω²`）+ `RotorState` + `dt` | `RotorStepResult`（`RotorState` + `RotorForce`） | `core/params`、`core/motor`（**调用**） | **`controllers`**；**`experiments`**；**不得重写推力映射**；**不做分配** |
| **`simulation/sensors/`** | 真值 `QuadState` + `time_s` +（可选）真值加速度 | `ImuMeasurement` | `core/state`、`core/params` | **`controllers`**（**不得被其 import**）；**`experiments`**；**不得修改真值**；**不做估计** |
| **`simulation/environment/`** | `QuadState` + `time_s` | `EnvironmentForces`（`F_dist`/`τ_dist`） | `core/state`、`core/params` | **`controllers`**；**`experiments`**；**不得读参数文件** |
| **`simulation/scheduler/`** | 时钟 + 积分器 + `SchedulerHooks` | `StepOutcome` 序列 | 本层（`clock`、`integrator`）；**注入的回调** | **直接 import `controllers` 具体类**（须经回调）；**墙钟** |
| **`simulation/runner/`** | `SimulationSpec` + 初态 + `SchedulerHooks` + provenance | `SimulationLog` | 本层全部；`core/params`（类型） | **`experiments`**；**`controllers` 具体类**（经回调）；不做物理计算 |
| **`simulation/`（包）** | — | — | `core/**`、`controllers/**`（A1） | **`experiments/**`** |

### 4.1 防重复实现（**最易出错处**）

| 已有 | 拥有 | `simulation/` 只拥有 |
|---|---|---|
| `core/dynamics` | **方程**（Newton-Euler + 陀螺耦合） | **聚合**（多来源力的合成与记录） |
| `core/motor` | **准静态映射**（`ω → T, Q`） | **转子动态**（滞后/饱和/积分） |
| `core/mixer` | **分配**（`Wrench → n=ω²`，SA-3） | 无（motors 只消费其输出） |
| `experiments/` | 验证 | 无（**不得 import**） |

> **规则**：**调用**已冻结的实现，**绝不重写**。Phase 4 已有先例：
> 外环的共享数学块被要求"**只有一个实现**"（`P4-CP-2`）。

---

## 5. 禁止修改区域

> **除非经过 ADR，以下区域一律不得修改。** 这是本项目最重要的工程纪律。

| 区域 | 内容 | 依据 |
|---|---|---|
| 🚫 **`controllers/`** | 全部控制律与编排（`reference.py`、`pipeline.py`、`rate/`、`attitude/`、`position/`） | D-033…D-062 |
| 🚫 **`core/dynamics`** | 刚体状态方程 | Phase 2 冻结 |
| 🚫 **`core/motor`** | 推力/反扭矩映射与饱和 | Phase 2 冻结（CF-9 准静态） |
| 🚫 **`core/mixer`** | 分配矩阵、SA-3、`AllocationFailure` | Phase 2 冻结（D-024） |
| 🚫 **`configs/`** | `quad_params.yaml`、`simulation_params.yaml` | L0 唯一参数源；改值须提升 `baseline_id`（SEP-3） |
| 🚫 **参数 schema** | `core/params/schema.py` 的字段与校验 | D-045…D-051、D-060 |
| 🚫 **`core/state`** | 13 维状态定义 | Phase 1/2 冻结（C-5） |
| 🚫 **`experiments/`** | 验证层 | D-053 / D-054 |
| 🚫 **`docs/theory/`** | 冻结数学公式 | Phase 1 |

**若确需修改上述任一区域**：

1. **先停下**，不要直接改；
2. 说明为何必须改、影响哪些冻结条目；
3. **新增 ADR**（编号从 **`D-064`** 继续，**不得**改动 `D-001…D-063`）；
4. 等人类批准后再实施。

> **ADR 编号规则**：新增编号**继续递增**；**不得重新编号或修改已有行**。

---

## 6. 实现顺序（推荐）

| 阶段 | 内容 | 交付物 | 备注 |
|---|---|---|---|
| **Phase 6-1** | **接口骨架** | ✅ **已完成**（`HEAD = 8a6557e`，47 项测试） | 无需重做 |
| **Phase 6-2** | **刚体动力学** | `simulation/dynamics` 实现：聚合 + 调用 `core/dynamics` | 建议同时实现 **正式积分器**（RK4），因其是动力学的直接依赖 |
| **Phase 6-3** | **电机模型** | `simulation/motors` 实现：`n_cmd → ω → RotorForces`；滞后默认 **0** | 默认准静态（**CF-9**）；`τ_m > 0` 需先裁决 `P6-0-O-2` |
| **Phase 6-4** | **传感器** | `simulation/sensors` 实现：偏置随机游走 + 噪声（默认 0） | 参数已存在，**无需改 schema** |
| **Phase 6-5** | **完整闭环** | `simulation/runner` 装配真实层；端到端可运行 | 首次与 Phase 3C/4-6 结果**可比** |
| **Phase 6-6** | **鲁棒性测试** | 质量/惯量摄动、传感器噪声、电机延迟、饱和、分配失败 | 见 `phase6_simulation_architecture.md` §9 |

**建议的内部顺序（Phase 6-2 内）**：

```
integrator（RK4 + 四元数归一化）
   → dynamics（聚合 + 调用 core/dynamics）
      → runner 装配一个"仅动力学"的最小闭环（无电机/传感器）
         → 悬停平衡测试（p, v, q, ω 恒定；对应 validation_plan S-01…S-03）
```

> **不要跳过"仅动力学"这一步**：先用**已知平衡点**验证积分器与动力学，
> 再引入电机与传感器，否则异常无法归因。

---

## 7. Codex 工作纪律

### 7.1 每个阶段必须做到

| 要求 | 具体 |
|---|---|
| ✅ **小提交** | 一个提交只做一件事；提交信息说明**为什么**，不只说**做了什么** |
| ✅ **`pytest`** | 必须通过；**不得**为通过而删除或放宽已有测试 |
| ✅ **`ruff`** | 必须 `All checks passed!` |
| ✅ **`mypy`** | 必须 0 问题。⚠️ **注意**：`pyproject.toml` 的 `files` 列表**不含 `simulation/`**，需显式加入命令（见 §10.2） |
| ✅ **交付报告** | 每阶段结束报告：改了什么、为什么、测试数、未做/不能做的部分 |

**验证命令（标准）**

```bash
python -m pytest -q
python -m ruff check .
python -m mypy                         # 当前只覆盖 core/controllers/tests
python -m mypy core controllers tests simulation   # ← 含 simulation（建议）
```

### 7.2 禁止

| 禁止 | 说明 |
|---|---|
| 🚫 **大范围重构** | 不重排目录、不改包结构、不重命名既有公共 API |
| 🚫 **顺手优化** | 不为了"更好看"改冻结代码；不调参改善曲线 |
| 🚫 **引入未授权依赖** | 不新增第三方库（除 `numpy`、测试工具） |
| 🚫 **新增算法** | **无 MPC / LQR / EKF / trajectory planner / 调参优化**（属未来阶段，须先裁决） |
| 🚫 **改参数改善结果** | 禁止为让曲线好看而改 `configs/` |
| 🚫 **扩大结论** | 不得把"**验证通过**"写成"**稳定性证明**"（见 §7.3） |
| 🚫 **删除有效测试** | 测试只可新增或按明确理由替换 |

### 7.3 结论强度纪律（**必须遵守**）

> 当前项目**已证明**：接口一致 · 符号正确 · 时序正确 · 链路闭合（**在列举工况上**）。
> 当前项目**未证明**：**Lyapunov 稳定** · **全局吸引域** · **抗扰性能** ·
> **噪声鲁棒性** · **真实飞行性能**。

* 轨迹收敛是**证据**，**不是稳定性证明**；
* 本项目**未构造任何 Lyapunov 函数**，**未声明任何吸引域**；
* 被控对象是**仿真基线**（准静态电机、无气动阻力、无传感器噪声）；
* 闭环使用**验收用 RK4**，按 **D-054** **禁止**提升为 `simulation/integrator`。

### 7.4 报告每个结果时**必须**附带（SEP-3）

`SimulationParams.baseline_id` ＋ **两份配置的 SHA-256** ＋ **git commit** ＋
假设编号（`A-01…A-12`）＋ **噪声/滞后是否启用** ＋ **未通过**的验证条目。

---

## 8. 当前开放项（含目前记录的建议）

> ⚠️ **状态如实说明**：下列 `P6-0-O-*` 在 Phase 6-0 文档中的状态是
> "**未冻结、留待裁决**"，各自**带一条建议**。
> **截至本报告生成时，尚无"已批准裁决"的记录**（`D-001…D-063` 中无对应条目）。
> 下面把**记录的建议**与**裁决结果**分列，避免把建议当裁决。

| ID | 事项 | 记录的建议 | **裁决结果** |
|---|---|---|---|
| **`P6-0-O-1`** | `dt_sensor_s` 的参数载体：新增 `sensor_rate_hz` ＋ 提升 `baseline_id`，或复用 `control_rate_hz` | 建议**先复用**（方案 B），避免改配置 | ⏳ **待裁决**（建议可用；若采纳则**无需改 `configs/`**） |
| **`P6-0-O-2`** | 转子滞后时间常数 `τ_m` 的参数载体；`τ_m > 0` 需先解除 **CF-9** 的准静态默认 | 建议 V1 **保持 0**（准静态），鲁棒性测试再开 | ⏳ **待裁决**（建议可用；已按此实现：默认关） |
| **`P6-0-O-3`** | `n_cmd` **开方位置**口径：`simulation/motors` 处理**指令**、`core/motor` 处理**映射** | **请确认该分工** | ⏳ **待裁决**（Phase 6-1 已按该分工实现并写明；若否决需调整 `motors`） |
| `P6-0-O-4` | **估计器仍缺**（原路线图 Phase 5 未开始）；V1 采用"理想传感器" | 建议**显式登记为未完成**，勿称"有估计器" | ⏳ 待裁决 |
| `P6-0-O-5` | `environment/` 扰动注入接口形状（`F_dist`/`τ_dist` 来源与可复现性） | Phase 6 实现时定 | ⏳ 待裁决 |
| `P6-0-O-6` | `simulation/dynamics` 是否持有时变状态（如质量随时间变化） | 建议 **V1 不持有**，只做聚合 | ⏳ 待裁决 |

**Codex 的行动建议**：
`P6-0-O-1` / `P6-0-O-2` / `P6-0-O-6` 的**建议**与当前实现**一致**，可按建议推进而**不需要**改配置；
`P6-0-O-3` 涉及 `core/motor` 与 `motors` 的职责划分，**若 Codex 认为分工需要改变，请先提 ADR**，
因为改动会触及"`core/motor` 保持开方职责"这一既有约定（CF-11 / D-022）。

---

## 9. 已知问题与遗留项（交接时必须知道）

| ID | 问题 | 严重度 | 处置建议 |
|---|---|---|---|
| **1** | 🐞 **`architecture.md` 的 ADR 行有一处顺序倒置**：`D-056`（第 457 行）排在 `D-055`（第 458 行）之前。**63 个 ID 齐全、唯一、无缺号**，仅**文件顺序**有一处倒置 | 低（**纯排版，不影响语义**） | 可安全修正（交换两行）；**不要**改任何 ADR 文本。先前多轮**追加**导致，非内容错误 |
| **2** | ⚠️ **`mypy` 的 `files` 列表不含 `simulation/`** ⇒ 默认 `mypy` **不会**检查仿真层 | 中（新代码可能漏检） | 建议把 `simulation` 加入 `pyproject.toml` 的 `[tool.mypy] files`。这是**配置变更**，Phase 6-1 未获授权，故未做 |
| **3** | ⚠️ **`configs/quad_params.yaml` 的 `meta.pending_items` 已过时**：仍称 "`control.altitude`/`control.position` — no frozen design yet"，而**五组控制参数全部已填充** | 低（无测试依赖；仅为文档不一致） | **`P5-O-6`，已延期**。修正会**变更配置哈希**（受 `tests/unit/test_baseline_config.py` 与 `baseline_vehicle.md` §4 联合锁定），须**同时**更新哈希记录 |
| **4** | ℹ️ **`tests/regression/` 为空**（0 项），但 `pyproject.toml` 已声明 `regression` marker | 低 | Phase 6 建立回归基线（`P3B3D-O-3` / `O-7`） |
| **5** | ℹ️ **`estimator: ideal`** 意为**没有估计器**；状态反馈**理想**（假设 A-12 仍然有效） | 低（但**不可误报**） | 报告结果时**必须**声明"反馈理想"，**不得**写成"有估计器" |
| **6** | ⚠️ **基线偏航权限远低于控制器限幅**：悬停时可行纯偏航力矩 `≈0.196 N·m`，而 `torque_limit_body_Nm = 5.0 N·m`（**25.5×**）。较大偏航指令会触发 `AllocationFailure`，故**悬停附近偏航实际不可执行** | 中（**冻结基线特性，非缺陷**） | **`P4-6-O-1`，保持开放**。高度/位置任务不受影响。**Codex 不要**为改善它而调参——须先 ADR |
| **7** | ℹ️ **位置环收敛缓慢**：3 m 阶跃约 **30 s** 收敛，伴小幅振荡尾巴（有界、非失稳） | 低（**已记录，未改善**） | **`P4-6-O-2`**。禁止为改善曲线调参 |
| **8** | ℹ️ **`3f353a8` 提交修复了 Phase 4-5 的 180° 偏航缺陷**（详见 §10.1） | — | **该修复已合入**；若 Codex 发现相关异常，先读 §10.1 |

### 9.1 ADR 行顺序倒置的精确位置（便于修复）

```
第 456 行  | D-054 | ...
第 457 行  | D-056 | ...   ← 应在 D-055 之后
第 458 行  | D-055 | ...   ← 应在 D-056 之前
第 459 行  | D-057 | ...
```

**修复方式**：交换第 457 与 458 两行（**逐行整行交换，不得跨行替换**——
本项目曾因跨行编辑长表格行而损坏 ADR，见 §10.2）。

---

## 10. 关键教训（避免重犯）

### 10.1 180° 偏航缺陷（最有价值的教训）

**事实**：Phase 4-5 的 `build_reference_rotation` 用 `x_b = normalize((ẑ_w × b) × b)` 构造机体
x 轴，对 **`+x_w` 倾角**给出 `x_b = −h`，即参考姿态含 **180° 偏航**。闭环表现为
**未激励轴横向漂移 0.62 m**。修复后 **`~1e-15`**。

**为什么单元测试没抓到**：产出的旋转矩阵**正交**、**`det = +1`**、**`R·ẑ_b = b`** 三条**全成立**
——而当时的测试**只断言这三条**。**它们全是必要条件，没有一条充分。**

**教训**：
> 断言"性质全成立"不等于断言"行为正确"。**必须**有一条**定义式**或**端到端**的断言
> （此处是"heading 必须指向前方"与"闭环横向必须为零"）。

### 10.2 编辑长表格行的教训

本项目**两次**因用"跨行/行首片段"作为编辑锚点而**损坏 ADR 表格**（其中一次截断了 `D-056`）。
**规则**：在 `docs/architecture.md` 的 ADR 表上**禁止用片段替换插入**；
一律**脚本追加 + 逐行对照 HEAD 验证**（`changed pre-existing: NONE`）。

### 10.3 结论强度与"验证≠证明"

见 §7.3。**Phase 4-6 的文档专门用一节声明**："本阶段结果只说明在列举工况上链路自洽，
**不是稳定性证明**"。**保持这个口径。**

### 10.4 docstring 假阳性

"控制器不 import `ParamLoader`"这类**源码扫描**测试，若用**纯文本**匹配，
会被**解释该禁令的 docstring** 自己打挂——本项目**发生过两次**。
**正确做法**：用 `tests/source_scan.py` 的 `executable_source()`（AST 去 docstring 后 `unparse`），
或 `imported_modules(path, runtime_only=True)`（区分 `TYPE_CHECKING` 与运行期）。

---

## 11. 复现附录（本报告所有事实的实测命令）

```bash
# HEAD 与工作树
git log --oneline -1                     # 8a6557e feat(simulation): scaffold ...
git rev-parse HEAD                       # 8a6557eff58b73e0dc56b4653ed2dc95391ce069
git status --short                       # （空）
git rev-list --count HEAD                # 36

# 测试
python -m pytest -q                      # 699 passed
python -m pytest -m unit --collect-only -q      # 565
python -m pytest -m physics --collect-only -q   # 134
python -m pytest -m regression --collect-only -q # 0

# 静态检查
python -m ruff check .                   # All checks passed!
python -m mypy                           # Success: 49 source files
python -m mypy core controllers tests simulation   # Success: 65 source files

# 冻结边界（AST 实测）
#   controllers/ 是否 import simulation/      -> 0 违反
#   simulation/  是否 import experiments/     -> 0 违反
python -c "import sys; sys.path.insert(0,'.'); \
from tests.source_scan import imported_modules; import pathlib; \
print([str(p) for p in pathlib.Path('controllers').rglob('*.py') \
       for m in imported_modules(p) if m.startswith('simulation')])"   # []

# ADR
grep -c '^| D-0' docs/architecture.md     # 63 行
#   D-001…D-063 齐全、唯一；仅第 457/458 行顺序倒置（D-056 在 D-055 前）
```

---

## 12. 关键文档索引（Codex 应先读这些）

| 文档 | 内容 | 必读性 |
|---|---|---|
| **`docs/simulation/phase6_simulation_architecture.md`** | **Phase 6 仿真架构（D-063）**：模块职责、数据流、时间模型、V1 边界、验证路线、实现边界 | ★★★ **实现前必读** |
| `docs/architecture.md` | 分层规则 **A1…A8**、目录映射、数据流、ADR **D-001…D-063**、开放问题 §10 | ★★★ |
| `docs/control/phase5_architecture_audit.md` | Phase 5 架构审计：逐层边界 + AST 实测证据 + `P5-O-1` 始末 | ★★ |
| `docs/control/verification_matrix.md` | **已证明 / 未证明**分表；652 项分类；覆盖缺口 | ★★★ **写结论前必读** |
| `docs/control/phase5_open_items.md` | 全部开放项归并（Closed / Deferred / Rejected / Frozen） | ★★ |
| `docs/control/phase4b6_verification.md` | 全链路闭环验证（D-061）；180° 偏航缺陷全过程 | ★★ |
| `docs/parameter_management.md` | SEP-1…4、校验规则 **V1…V15**、派生量纪律 | ★★ |
| `docs/theory/assumption.md` | 模型假设 **A-01…A-12**（V1 的物理边界来源） | ★★ |
| `docs/reference/baseline_vehicle.md` | 基线参数推导、四项目标、**两份配置哈希**（SEP-3） | ★ |
| `docs/validation_plan.md` | 验证条目与冻结公式的映射、阶段门禁 | ★ |

---

## 13. 交接清单（Codex 起步动作）

1. **确认基线**：`git log --oneline -1` 应为 `8a6557e`；`git status --short` 应为空。
2. **跑通验证**：`pytest -q`（699）、`ruff check .`、`mypy core controllers tests simulation`。
3. **读 §12 的 ★★★ 三份文档**，特别是 Phase 6 架构与验证矩阵。
4. **确认开放项**：§8 的 `P6-0-O-1…O-3` **尚无正式裁决**；按**记录的建议**推进
   （三者与当前实现一致，**不需要改 `configs/`**）。若需偏离建议，**先提 ADR**。
5. **从 Phase 6-2 开始**：先实现**正式积分器**（RK4 + 四元数归一化），
   再实现 `dynamics` 聚合，然后跑**悬停平衡**。
6. **每个阶段**：小提交 → `pytest` / `ruff` / `mypy` → 交付报告 → 停下等复核。
7. **不可触碰**：§5 的禁止区域。**需要改就先提 ADR（编号从 `D-064` 起）**。

---

## 14. 项目当前位置（一页速览）

```
仓库      E:\deepseekworks\QuadControl-Lab-v2        分支 main
HEAD      8a6557e  (Phase 6-1 骨架)                  工作树 干净
提交数    36
ADR       D-001 … D-063 （63 条，唯一；一处行序倒置见 §9）
测试      699 passed  =  unit 565  +  physics 134  +  regression 0
静态      ruff 干净 ; mypy 干净（65 文件，含 simulation）

架构      L5 experiments/ 验证层（冻结）
          L4 simulation/  正式仿真层  ← 骨架已建，物理待实现【Codex 的工作区】
          L3 controllers/ 控制链      （冻结，禁止修改）
          L2 core/motor, core/mixer   （冻结，禁止修改）
          L1 core/dynamics, core/state（冻结，禁止修改）
          L0+ core/params/            （冻结，禁止修改）
          L0  configs/                （冻结，禁止修改）

参数      quad_params.yaml        schema 2.4.0  confirmed   c479b5ef…b02ee28
          simulation_params.yaml  baseline     sim-baseline-1  496812f4…71df
          控制组：rate 14 / attitude 5 / altitude 6 / position 4 / limits 1  （全部已填充）
          传感器：estimation.* 全为 0（理想）；estimator = ideal（无估计器）

核心边界  simulation 可调用 controllers ；controllers 不得 import simulation
          experiments ≠ simulation ；验证层 RK4 不得复用（D-063 / D-054①）
          控制器只接受注入参数，不读配置（D-038 / A6 / A7）
```

**当前一句话位置**：
> **控制链全部完成并冻结；验证层完成；仿真层的"接口与机制"完成，"物理内容"尚未开始。**
> Codex 的任务是**在 `simulation/` 内填充物理实现**，而**不触碰**任何冻结区域。
