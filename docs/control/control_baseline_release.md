# Phase 3B-3d 控制基线发布（Control Baseline Release）

> **状态: RELEASED（只读汇总；不引入任何新控制设计，不修改任何代码）**
> **审核: ✅ 通过 —— Phase 3B 控制基线冻结（Phase 3B 完成）**
> 文档版本: `1.1.0`（`1.0.0` = 交付；`1.1.0` = 审核裁决同步：延期 `P3B3D-O-1`，见 §8）
> 阶段: **Phase 3B-3d — Control baseline release**
> 基线: `HEAD = c975022`（Phase 3B-3c 裁决同步）+ **D-001…D-054**
> 上游依据: [`attitude_controller_design.md`](attitude_controller_design.md)（AT-*，v1.2.0）·
> [`rate_controller_design.md`](rate_controller_design.md)（RC-*，v1.1.0）·
> [`attitude_control_interface.md`](attitude_control_interface.md)（AC-*，v1.1.0）·
> [`phase3b3b3_decisions.md`](phase3b3b3_decisions.md)（PB-1…PB-6）·
> [`phase3b3c_decisions.md`](phase3b3c_decisions.md)（VC-1…VC-4）·
> [`../architecture.md`](../architecture.md) §3（分层）§5.1（F1–F7）§9（D-001…D-054）
>
> **📌 本阶段只做五件事**（与指令逐条对应）：
> ① 汇总四个控制组件 ② 建立"公式 → 代码模块"映射 ③ 建立"已验证/未验证"性质清单
> ④ 建立 Phase 4 入口条件 ⑤ 对 D-001…D-054 做**只读一致性扫描**。
>
> **本阶段**：**只新增本文件**。**未修改**任何代码（`core/**`、`controllers/**`、
> `simulation/**`、`experiments/**`、`configs/**`、`tests/**` 全部不变）；
> **未新增**控制算法；**未进入** altitude/position。
>
> **本阶段裁决登记为 `docs/architecture.md` 的 `D-055`。**

---

## 0. 发布范围与"已验证"的准确含义

本文件是**控制基线的只读汇总**。它不新增设计、不放宽契约、不提升任何结论的强度。

> **"已验证"= 在冻结参数集 + 明确列举的工况下有**可执行证据**（`pytest` 可复现的断言）。
> 它**不等于**"已证明对所有工况成立"。每条性质的**适用边界**见 §3。

**基线可执行状态（本轮实测，`HEAD = c975022`）**

| 项 | 结果 |
|---|---|
| `pytest -q` | **538 passed**（43.75 s） |
| `ruff check .` | **All checks passed!** |
| `mypy` | **Success: no issues found in 40 source files** |
| 工作树 | 干净（本阶段除本文件外无改动） |

**测试规模分解（`--collect-only` 实测）**

| 标记 | 数量 | 说明 |
|---|---|---|
| `unit` | 432 | 逐模块契约与数学断言 |
| `physics` | 106 | 不变量、往返一致性、闭环物理断言 |
| `regression` | **0** | **尚未启用**（P6 的回归基线；见 §3.4） |
| **合计** | **538** | |

**控制基线直接相关的测试（250 项）**

| 测试文件 | 数量 | 覆盖对象 |
|---|---|---|
| `tests/unit/test_control_params.py` | 89 | 参数模式、冻结键集、派生量不落盘（D-045…D-051） |
| `tests/unit/test_attitude_controller.py` | 59 | 姿态环（AT-*） |
| `tests/unit/test_rate_controller.py` | 43 | 速率环（RC-*） |
| `tests/unit/test_controller_pipeline.py` | 39 | 编排边界（PB-*，含端到端双延迟恒等式） |
| `tests/physics/test_closed_loop_attitude.py` | 20 | 最小闭环（VC-*、S-37 ①/④） |
| **合计** | **250** | |

---

## 1. 组件汇总（指令 ①）

四个组件的**职责边界**是这次发布最需要冻结的内容：它们合起来构成
"参考姿态 → 物理扳手"的完整通路，且**每一层只做一件事**。

### 1.1 总览

| 组件 | 文件 | 层 | 输入 → 输出 | 拥有的状态 |
|---|---|---|---|---|
| **AttitudeController** | `controllers/attitude/controller.py` | L3 | `(q_wb, ω_b, AttitudeReference)` → `AttitudeCommand` | 误差/倾角量、饱和标志、步计数 |
| **RateController** | `controllers/rate/controller.py` | L3 | `(ω_b, AttitudeCommand, T_cmd, AllocationFeedback?)` → `Wrench` | **积分 `ξ`**、`ω_prev`、门 `g`、分配器回声 |
| **ControllerPipeline** | `controllers/pipeline.py` | L3 | `(QuadState, AttitudeReference, T_cmd, dt, feedback?)` → `ControlStep` | **仅一个步计数器** |
| **ClosedLoopVerification** | `experiments/closed_loop_verification.py` | L5 | `(初态, 参考, 时长)` → `ClosedLoopLog` | 物理状态、仿真时间、日志 |

> **唯一的积分器状态在速率环**（D-036）：姿态环**无积分**，管道**无状态**，
> 验证层持有的是**物理状态**而非控制器状态。

### 1.2 AttitudeController（外环 / 姿态）

* **契约**：`update(*, attitude_wb, omega_body_radps, reference) -> AttitudeCommand`。
* **发布量**：`AttitudeCommand{omega_ref_body_radps, alpha_ref_body_radps2}`——
  **不含 `Wrench`**（D-041），因为姿态环不掌握推力。
* **数学**：纯 P + 方向保持的倾斜限幅 + 逐分量偏航限幅 + 参考前馈；
  **无积分**（D-036）、**无微分项**（AT-21）。
* **注入**：`AttitudeControlParams`（5 键，D-038 只注入）。构造时**派生**一次
  `tilt_error_bound = 2·sin(max_tilt_rad/2)`（AT-C4a / D-043）——**派生量不落盘**。
* **刻意不消费**：`omega_body_radps` 为**签名完整性**而保留，本实现**不使用**（CL-12）；
  阻尼不得在此出现，否则与速率环的 D 项重复。
* **饱和报告**：`AttitudeSaturationFlag{TILT_LIMIT, YAW_RATE_LIMIT}`，
  仅在**真实介入**（比值 `< 1`）时上报。

### 1.3 RateController（内环 / 角速率）

* **契约**：`update(*, omega_body_radps, command, total_thrust_N, feedback=None) -> Wrench`。
* **数学**：参考角加速度形式的 PID——
  `u_cmd = Kp⊙e_ω + Ki⊙ξ − Kd⊙ω̇_meas`，随后加加速度前馈、限幅、乘 `I`、加陀螺前馈、再限幅。
* **推力直通**：`total_thrust_N` **原样透传**（RC-8）；改写推力即为静默篡改控制需求（FB-4）。
* **唯一执行机构**：抗积分饱和的 `AllocationFeedback` 消费者（D-034 / AT-36）。
* **状态**：`ξ`（Body FLU，单位 rad）· `ω_prev`（D 项差分）· gate `g` · 分配器回声。
* **顺序是承重的**：先按 `ξ(k)` 计算输出，**再**存 `ξ(k+1)`（CL-6 / RC-U4′ 与 RC-I3 的索引一致性）。
* **重置**：`reset_integral()` **仅显式调用**；控制器**从不**自行清零（RC-I5）。

### 1.4 ControllerPipeline（编排边界）

* **契约**：`step(*, state, reference, total_thrust_N, dt_control_s, feedback=None) -> ControlStep`。
* **顺序固定**：**先姿态、后速率**。反向**不可表达**——速率环的参考**就是**姿态环的输出（AT-38）。
* **一个 `step` = 一个控制周期**：不分配、不积分、不推进时间。
* **`dt` 校验而非拥有**：管道**要求调用方声明 `dt`**并与速率环的注入周期比对，
  不一致即 `PipelineStepError`（避免把 `dt_physics_s` 当 `dt_control_s` 静默误缩放）。
* **无时钟**：管道从不读时间；`step_index` 是周期计数，**不是**时间。
* **反馈只回速率环**：直通、不存储，从而**精确保留** AC-22 的一步延迟，**不引入第二个延迟**。

### 1.5 ClosedLoopVerification（最小闭环验证层）

* **契约**：`run(...) -> ClosedLoopLog`；闭环链路为
  `attitude → rate → wrench → allocate → motor → dynamics → state`。
* **积分器**：**局部定步长 RK4**，**仅用于验证**（D-054 ①）。Phase 6 的正式
  `simulation/integrator` **必须独立实现**。
* **推力**：`T = m·g`；**矩臂由转子力复合**，与冻结混控矩阵的第 2/3 行一致（不引入自己的矩臂）。
* **失败**：**记录而不修复**，不 clip、不自动终止（NF-1 / FB-4 / S-37 ④）。
* **时间**：只用**仿真时间**（`time_s = index · dt_control_s`），禁止墙钟。
* **日志**：`ClosedLoopLog.to_rows()` 是 **Phase 6 日志基线**，但**不是**冻结 schema（D-054 ②）。

---

## 2. 数学公式 → 代码模块映射（指令 ②）

约定：Body FLU、世界 ENU（D-001/D-002）；四元数标量在前 `[w,x,y,z]`，Hamilton 积（D-004）；
`⊙` 表示逐分量乘（三轴独立增益，D-040）。**"锚定"列给出冻结条目的唯一来源。**

### 2.1 姿态环（AttitudeController）

| # | 公式 | 代码位置 | 锚定 |
|---|---|---|---|
| E-1 | `q_e = q_bw ⊗ q_ref_wb` | `controller.py:205` `quaternion_multiply(quaternion_conjugate(attitude), reference)` | AT-E1 |
| E-2 | `q_e ← ±q_e`，取标量部 `≥ 0` | `controller.py:155` `shortest_path_quaternion`；用于 `:206` | AT-S4 / AT-S3′（180° 平局规则） |
| E-3 | **`e_att = 2·vec(q_e)`** | `controller.py:207` `2.0 * q_error[1:]` | **AT-E3**（见下列警告） |
| E-4 | `e_att,norm = 2·sin(θ/2)` | 同 E-3 的模长；`_error_magnitude` `:282` | AT-E4 / AT-8 |
| C-1 | `ω_p = Kp_att ⊙ e_att` | `controller.py:286` `self._kp * error` | AT-C1 |
| C-2 | 倾斜限幅 `ω_p,xy ← ω_p,xy · min(1, e_max/e_tilt)` | `controller.py:289–296` | AT-C4 / AT-C4a |
| C-3 | 偏航限幅 `ω_p,z ← clip(ω_p,z, ±max_yaw_rate_radps)` | `controller.py:301–302` | AT-C4b / D-043 / D-048 |
| C-4 | `ω_cmd = ω_p + ω_ref_ff`（缺省 `0`） | `controller.py:313–316` | AT-C3 / D-042 |
| C-5 | `α_cmd = α_ref`（缺省 `0`） | `controller.py:318–321` | AT-C4 / D-041 |
| C-6 | `e_max = 2·sin(max_tilt_rad/2)`（构造期派生） | `controller.py:233` | AT-C4a / D-043 / D-051 |

> ⚠ **AT-10 更正记录（CL-11）**：设计文档 AT-10 曾给出矩阵等价形式
> `2·(q_e,w·I₃ + [q_e,vec]×)·q_e,vec`。该形式**并不等价**——
> 因 `[v]× v ≡ 0`，它退化为 `2·q_e,w·q_e,vec`，模长为 `sin θ`（在 180° 处**归零**）。
> **实现保留 `e_att = 2·vec(q_e)`**；测试同时钉住 90°（`√2`）与 180°（`2`）。
> 该更正在 `attitude_controller_design.md` 中已带 **CORRECTION NOTICE**。

### 2.2 速率环（RateController）

| # | 公式 | 代码位置 | 锚定 |
|---|---|---|---|
| R-1 | `ω_ref = ω_ref,cmd`（`enable_rate_ff=true`）否则 `0` | `controller.py:253` | **RC-E1** / **D-039** |
| R-2 | `e_ω = ω_ref − ω_b` | `controller.py:254` | **RC-E1** |
| R-3 | `ω̇_meas = (ω(k) − ω(k−1))/dt`（首步为 `0`） | `controller.py:257–260` | **RC-U9** |
| R-4 | **门** `g = 1 ⟺ feedback≠None ∧ allocation_ok ∧ α ≥ 1−ε_α`，否则 `0` | `controller.py:359–370` `_accumulation_gate` | **RC-AW1/RC-AW2** / **D-034** |
| R-5 | `u_cmd = Kp⊙e_ω + Ki⊙ξ(k) − Kd⊙ω̇_meas` | `controller.py:270` | **RC-U4′**（`ξ(k)` 非 `ξ(k+1)`，CL-6） |
| R-6 | `u_cmd ← clip(u_cmd, ±u_max_body_radps2)` | `controller.py:271` + `_limit_vector:382` | RC-U13 / RC-U15 |
| R-7 | `ξ(k+1) = clip(ξ(k) + dt·e_ω, ±integral_limit_body_rad)` **仅当 `g > 0`** | `controller.py:277–282` + `_project_integral:387` | RC-I3 / RC-I7 / **RC-AW4（冻结不清零）** |
| R-8 | `u = u_cmd + α_ref`（缺省 `0`） | `controller.py:299–301` | **RC-U5** / D-041 |
| R-9 | `τ = I·u` | `controller.py:303` | **RC-U7** |
| R-10 | `τ ← τ + ω × (Iω)`（`enable_gyro_ff=true`） | `controller.py:304–305` | **RC-U6** / **D-039** |
| R-11 | `τ ← clip(τ, ±torque_limit_body_Nm)` | `controller.py:306` + `_limit_vector:382` | RC-U15 / FB-1 |
| R-12 | `Wrench{total_thrust_N = T_cmd, torque_body_Nm = τ}`（`T` 直通） | `controller.py:315` | **RC-8** / F3 |

> **调用顺序冻结（RC-U15）**：PID → 加速度前馈 → 加速度限幅 → `I` → 陀螺前馈 → 力矩限幅。
> **`ε_α = 1e-9` 是实现常量**（`controllers/rate/config.py`，CL-8），不是设计常量。

### 2.3 编排与反馈延迟（ControllerPipeline）

| # | 恒等式 | 代码位置 | 锚定 |
|---|---|---|---|
| P-1 | `command = Attitude.update(state, ref)` | `pipeline.py:167–171` | AT-38 / D-033 |
| P-2 | `wrench = Rate.update(state, command, T, feedback(k−1))` | `pipeline.py:176–181` | PB / D-052 |
| P-3 | `dt_caller == dt_rate`，否则 `PipelineStepError` | `pipeline.py:214–237` | D-035 |
| P-4 | `feedback` 只进速率环、**不存储** | `pipeline.py:176–181` | D-034 / AT-36 |
| P-5 | 反馈一步延迟：第 `k` 周期用第 `k−1` 周期的报告 | `AC-22` | **AC-22 / PB-4** |

> **端到端双延迟恒等式**（`phase3b3b3_decisions.md`，39 项测试含此断言）：
> `τ(k) = I·(Kp⊙e_ω(k) + Ki⊙ξ_reported(k−1))`，且**第 0 周期门为关**。

### 2.4 闭环验证层（ClosedLoopVerification）

| # | 公式 / 机制 | 代码位置 | 锚定 |
|---|---|---|---|
| V-1 | 每控制周期 10 个物理子步（由 `dt_physics_s`/`dt_control_s` 派生） | `closed_loop_verification.py` | D-035 / VC-3 |
| V-2 | 定步长 RK4 推进 `state_derivative` | 同上（局部实现） | **D-053 / D-054 ①** |
| V-3 | 推力 `T = m·g`，逐周期记录 | 同上 | RC-8 / VC-3 |
| V-4 | 矩臂复合 `τ = Σ r_i × (T_i ẑ_b)` 与冻结 `A` 第 2/3 行一致 | 同上 `_torque_from_rotor_forces` | D-15/D-16/X-7 |
| V-5 | `time_s = index · dt_control_s`（无墙钟） | 同上 | `forbid_wall_clock` |
| V-6 | 失败**记录不修复**（不 clip、不终止） | 同上 | NF-1 / FB-4 / S-37 ④ |

---

## 3. 已验证 / 未验证性质清单（指令 ③）

> **读法**：每个 ✅ 都对应一条**可复现的断言**；每个 ⛔ 都写明**为什么现在不能声称**
> 以及**由哪个阶段承接**。本清单**不提升**任何结论的强度。

### 3.1 ✅ 已验证（有可执行证据）

**A. 数学与契约**

| 性质 | 证据 | 锚定 |
|---|---|---|
| `e_att = 2·vec(q_e)`，含 90°/180° 定点 | `test_attitude_controller.py` | AT-E3 / **CL-11** |
| 最短路径与 180° 平局规则确定性 | 同上 | AT-S3′ / AT-S4 |
| 倾斜限幅**方向保持**（只缩放 `xy`，不改方向） | 同上 | AT-C4 |
| 偏航限幅**逐分量**、与倾斜形状分离 | 同上 | AT-C4b |
| 姿态环**无积分、无微分项** | 同上（含 AST 源码扫描） | D-036 / AT-21 |
| 速率环 `ξ(k)`→输出、`ξ(k+1)`→存储的**顺序** | `test_rate_controller.py` 增量恒等式 | **CL-6 / RC-U4′** |
| 门 `g` 的四条真值路径 | 同上 | RC-AW2 / D-034 |
| 冻结不清零（`g=0` 时 `ξ` 逐位保持） | 同上 + 闭环失败步 | **RC-AW4 / D-028 / S-37 ①** |
| 限幅与积分投影**上报**而非静默 | 同上（`SaturationFlag`） | RC-I7 / RC-U13 |
| 调用顺序 RC-U15（PID→FF→限幅→`I`→陀螺→限幅） | 同上 | RC-U15 |
| 推力**直通**不被改写 | 同上 + 闭环 `T == m·g` | RC-8 / FB-4 |
| 管道**先姿态后速率**、反馈只进速率环 | `test_controller_pipeline.py` | AT-38 / D-034 |
| `dt` 不匹配**响亮失败** | 同上（39 项含 `dt_physics_s` 误传） | D-035 |
| 端到端**双延迟恒等式** | 同上 | AC-22 / PB-4 |

**B. 分层与依赖（规则 A1/A2/A4/A7）**

| 性质 | 证据 |
|---|---|
| 控制器**不读文件**、不 import `ParamLoader` | `test_*_controller.py` / `test_controller_pipeline.py` 源码扫描 |
| 控制器**不 import `core.dynamics`** | 同上（A4 / D-038） |
| 验证层**必须调用** `allocate`/`state_derivative`/`rotor_forces`，且**不含**增益名、不含外层环名称 | `test_closed_loop_attitude.py` |
| 参数模式**冻结键集** + 未知键拒绝 + 派生量不落盘 | `test_control_params.py`（89 项） |

**C. 闭环行为（冻结基线参数集）**

工况：绕 `+x_b` 偏 5°、零角速度、水平参考、`duration_s = 2 s`、
`dt_physics_s = 0.001`、`dt_control_s = 0.01`（10 子步/周期）。

| 量 | 实测 | 判读 |
|---|---|---|
| 周期数 / 物理步数 | 300 / 3000 | — |
| 姿态误差 `\|e_att\|` | `8.72e-2` → **`1.26e-4`**（~700×） | 收敛 |
| 单调性 | **逐周期不增** | 无正反馈 |
| `ω_x` | 首周期 `< 0`（恢复方向），末值 `≈ −1.2e-3 rad/s` | 符号链正确 |
| 未激励轴 `ω_y`,`ω_z` | `< 1e-17` | 轴解耦 |
| 分配失败 | **0** | 未触及可行域边界 |
| 饱和标志 | 无 | `u_max` 未绑定 |
| 四元数漂移（归一化前） | `2.2e-16`（阈值 `1e-10`） | 健康 |
| 确定性 | 两次运行状态/积分/力矩**逐位相同** | P6 |

> **正面印证 D-036**：残差角速度比姿态误差衰减得**更慢**——姿态环无积分，
> 稳态精度的收尾由**速率环积分**承担（AT-28）。

### 3.2 ⛔ 未验证 / 不得声称

| 未验证性质 | 为什么不能声称 | 承接阶段 |
|---|---|---|
| **全局渐近稳定性** | 只有单一小角工况的**数值**证据，无 Lyapunov 证明；`ζ(Kd)` 在速率环无冻结算式（CH-3） | （不在路线图内，须显式立项） |
| **大角机动**（`e_att` 接近 180°） | 仅在**单元级**钉住 180° 取值；**闭环大角收敛未测** | Phase 6 工况表 |
| **饱和 + 分配失败工况级闭环** | 契约级（S-37 ①/④）已有 20 项证据；**工况级**未覆盖 | **P3B3C-O-2 → Phase 6** |
| **`u_max` / `torque_limit` 绑定时的行为** | 5° 释放未触及任一限幅（饱和标志为空） | Phase 6 工况表 |
| **执行机构动力学**（电机一阶滞后、转速饱和） | 验证层用**力/力矩直通**；`core.motor` 仅作准静态映射（A-06） | Phase 6 工况表 |
| **离散化稳定性边界**（`dt_control_s` 扫描） | 只测了 `0.01 s` 单点；无采样率鲁棒性证据 | Phase 6 |
| **抗积分饱和的"恢复"行为** | 只证明 `g=0` 时**冻结**；未测冻结后重新确认的恢复轨迹 | Phase 6 工况表 |
| **惯量组合入口** | `P3B1-O-1` **延期**：惯量仍由**验证层注入**，无统一入口 | 与 `P3B3B3-O-1` 同源（待立项） |
| **正式积分器** | 现有 RK4 **仅验证用**（D-054 ①）；`simulation/integrator` **必须独立实现** | **Phase 6** |
| **日志 schema 冻结** | `to_rows()` 只是**基线**，字段仍可增删（D-054 ②） | **Phase 6（O-7）** |
| **回归基线** | `regression` 标记**已声明但 0 项** | Phase 6（P6） |
| **altitude / position** | 本轮**明确禁止**进入 | **Phase 4** |
| **估计器 / 传感器** | 验证层直接读真值状态，无噪声、无延迟、无观测器 | Phase 5 |
| **执行器分配的最优性** | 只验证"分配→电机往返"与矩臂一致性，不涉及分配 **最优性** | （不在路线图内） |

### 3.3 已知证据缺口（诚实披露）

| 缺口 | 现状 |
|---|---|
| 参考项目**无钉住提交** | `Betaflight` / `ArduPilot` 的结论为【S】搜索来源；`api.github.com`、`raw.githubusercontent.com`、`github.com`、`deepwiki.com` 在本环境**不可达**，无法升级为【P】 |
| `README.md` 测试数**过时** | 仍写 "Phase 2.6 … 288 项测试通过"，与现状 **538** 不符。**本阶段未授权修改，故保留** |
| `controllers/position/.gitkeep` **有意保留** | 与已删除的 `controllers/{rate,attitude}/.gitkeep` 不一致，但 position 目录属 Phase 4 范围，**有意不动** |

### 3.4 冻结基线参数集（数值）

| 键 | 值 | 分类 | 来源 |
|---|---|---|---|
| `kp_rate_{roll,pitch,yaw}` | `20.0` 1/s | CH-1 | Phase 3B-1 |
| `ki_rate_{roll,pitch,yaw}` | `4.0` 1/s² | CH-2 | `= kp_rate²/100`（choice-derived） |
| `kd_rate_{roll,pitch,yaw}` | `0.05` — | CH-3 | Phase 3B-1 |
| `integral_limit_body_rad` | `4.0` rad | CH-4 | `= kp_rate/5` |
| `u_max_body_radps2` | `60.0` rad/s² | CH-5 | `= 3·kp_rate` |
| `torque_limit_body_Nm` | `5.0` N·m | CH-6 | Phase 3B-1（**非**混控 clip，FB-1） |
| `kp_att_{roll,pitch,yaw}` | `2.0` 1/s | CH-9 | **`= 0.1·kp_rate`（D-051）** |
| `max_tilt_rad` | `0.5235987755982988` rad | CH-10 | 30°（D-043） |
| `max_yaw_rate_radps` | `2.0` rad/s | CH-11 | D-048（名称冻结） |
| `max_thrust_N` | `null` | — | Phase 4（D-049 最终形状） |
| `control.altitude` / `control.position` | `null` | — | Phase 4（显式空占位类） |
| `dt_physics_s` | `0.001` s | — | 1 kHz |
| `control_rate_hz` | `100.0` | — | ⇒ `dt_control_s = 0.01`（**派生，不落盘**，D-035） |

> **分类说明（D-050）**：以上控制值**全部是** `simulation baseline design choice`（CH）——
> 没有一个是 DV（由物理参数派生），也没有一个是 ST（标准常量），
> **没有任何一个是实测值**，也**没有任何一个**来自真实飞控的"最佳值"。
> 即使是"由其他选择算出来"的值（如 `ki_rate`），**由选择算出的仍是选择**。
>
> **参数文件哈希**：`configs/quad_params.yaml` = `c82d0c38…0ad6`（schema `2.3.0`）；
> `configs/simulation_params.yaml` = `496812f4…71df`（本阶段未改动）。

---

## 4. Phase 4 入口条件（指令 ④）

Phase 4 = altitude / position。以下条件**必须全部满足**方可进入；
每条都给出**验证手段**，不留"口头承诺"。

### 4.1 硬性前置（P4-Gate，必须全部为 ✅）

| # | 条件 | 验证手段 |
|---|---|---|
| **G-1** | `HEAD` 上 `pytest` **538 passed**、`ruff` 干净、`mypy` 40 文件 0 问题 | 命令实录（本文件 §0） |
| **G-2** | 控制侧**零改动**：D-033 / D-034 / D-038 / D-041 / D-052 / D-053 全部保持原样 | `git diff` 为空；本文件 §5 扫描结论 |
| **G-3** | `AllocationFeedback` **契约不变**（6 字段，连续量，非布尔） | `controllers/reference.py` 字段集测试 |
| **G-4** | 姿态环**仍无积分**、速率环**仍是唯一积分器**（D-036） | `test_attitude_controller.py` 源码扫描 |
| **G-5** | 参数模式冻结键集**未被放宽**（`control.rate`/`control.attitude` 仍必填） | `test_control_params.py`（89 项） |
| **G-6** | 本文件 §3.2 的 ⛔ 项**未被误当作已验证**输入 Phase 4 设计 | 评审确认（本文件为唯一入口清单） |

### 4.2 Phase 4 设计必须遵守的约束（承自已冻结裁决）

| # | 约束 | 来源 |
|---|---|---|
| **C-1** | 外环**只产出** `total_thrust_N` 与**参考姿态轨迹**；`Wrench` 仍由速率环产出 | D-033 / D-041 / F3 |
| **C-2** | 外环**不得**消费或旁路 `AllocationFeedback`——它只有一个消费者（速率环） | D-034 / AT-36 |
| **C-3** | 外环**不得**读文件、不得依赖 `ParamLoader`、不得 import `core.dynamics` | D-038 / A4 / A7 |
| **C-4** | 所有新增益必须**注入**并经 `core/params` 类型化；`control.altitude`/`control.position` 由**空占位类**变为**类型化类**，并登记新 ADR | D-045 / D-046 / D-047 |
| **C-5** | 新键命名遵循**单位后缀**纪律（`_m`、`_mps`、`_rad`、`_N`） | D-048 |
| **C-6** | `max_thrust_N` 离开 `null` 时必须给出**可行性依据**（`max_tilt_rad` 已迁走，不得回迁） | D-043 / D-049 |
| **C-7** | 新控制值默认分类为 **CH**，除非能给出 DV 派生链 | D-050 |
| **C-8** | 俯仰/滚转外环增益若沿用"系数×内环"惯例，须**显式登记**并说明比值的物理含义 | D-051 先例 |
| **C-9** | 不得把验证层的 RK4 提升为正式积分器；Phase 6 的 `simulation/integrator` **独立实现** | **D-054 ①** |
| **C-10** | 不得把 `to_rows()` 当作冻结 schema | **D-054 ②** |
| **C-11** | 惯量**组合入口仍未决**（`P3B1-O-1` 延期）：Phase 4 **不得**顺带决定它 | **D-054 ③** |

### 4.3 进入 Phase 4 前**必须显式立项**的开放项

| 开放项 | 内容 | 现状 |
|---|---|---|
| `P3B1-O-1` / `P3B3B3-O-1` | 惯量统一组合入口 | **延期**（D-054 ③）；验证层继续注入 |
| `P3B3C-O-2` | 饱和 + 分配失败的工况级闭环测试 | **延期至 Phase 6** |
| `P3A-O-5` / `P3B1-O-8` / `P3B2-O-7` | 验证项编号体系 | 未决 |
| `R3B-O-11`、`R3B-O-6…O-8` | 见 `docs/architecture.md` §10 | 未决 |
| `P3B3C-O-4` / `P3B3C-O-5` | 见 `phase3b3c_decisions.md` §6 | 未决 |
| `O-7` | 正式日志 schema | Phase 6 |

> **衔接建议（非强制）**：Phase 4 的第一步应是**设计文档**（altitude/position 接口 +
> 数学），而非代码；且外环与内环的**唯一接口**是
> `total_thrust_N` 与 `AttitudeReference`，建议先冻结该接口再写律。

---

## 5. ADR 只读一致性扫描报告（指令 ⑤）

**方法**：以只读方式解析 `docs/architecture.md` §9 的 ADR 表，逐行按 GFM 表格语义
切分（**转义 `\|` 不参与分列**），核对 ID 完整性、唯一性、顺序、列结构与状态词表。
**未修改** `docs/architecture.md` 的 §9 内容（仅在本轮追加一行 D-055）。

### 5.1 结构完整性

| 检查项 | 结果 |
|---|---|
| ADR 行数 | **54** |
| ID 覆盖 | **D-001 … D-054 连续无缺号** |
| ID 唯一性 | **54 个 ID 全部唯一**（无重复行） |
| 顺序 | **严格升序**，无错位 |
| 列数 | **54/54 行均为 4 列**（`ID` / `决策` / `状态` / `依据`） |
| 行边缘 | 所有行首尾均为空段（GFM 合法） |
| `决策` 列空值 | **无** |
| `依据` 列空值 | **无** |

> **一处需说明的"疑似异常"（已排除）**：初次按 `字符 \| 出现次数` 统计时，
> `D-034` 行（7 个 `\|`）与 `D-045` 行（6 个 `\|`）看似多列。
> 经核验，这些是**正确转义的 `\|`**，用于在表格单元内书写联合类型与绝对值：
> `Wrench\|None`、`str\|None`、`Mapping[str, float] \| None`（D-045）。
> 剔除转义后**两行均为标准 4 列**。**这不是表格损坏，无需修复。**

### 5.2 状态词表一致性

| 状态 | 数量 |
|---|---|
| `FROZEN`（无阶段标注） | 9 |
| `FROZEN (Phase 1)` | 8 |
| `FROZEN (Phase 1 审核)` | 6 |
| `FROZEN (Phase 3A 审核完成)` | 5 |
| `FROZEN (Phase 1 审核完成)` | 4 |
| `FROZEN (Phase 3B-2 审核完成)` | 4 |
| `FROZEN (Phase 3B-3a 裁决同步)` | 4 |
| `FROZEN (Phase 3B-1 审核完成)` | 3 |
| `FROZEN (Phase 3B-3a 审核完成)` | 3 |
| `FROZEN (Phase 1 最终审核)` | 2 |
| `FROZEN (Phase 2)` / `(Phase 2.5 审核)` / `(Phase 2.6)` | 各 1 |
| `FROZEN (Phase 3B-3b-3 交付)` | 1 |
| `FROZEN (Phase 3B-3c 交付)` | 1 |
| `FROZEN (Phase 3B-3c 裁决同步)` | 1 |

**结论**：
* **54 行状态全部以 `FROZEN` 开头，无 `PROPOSED` / `SUPERSEDED` / `DEPRECATED` 残留**。
* 阶段标注**粒度不统一**（`Phase 1` / `Phase 1 审核` / `Phase 1 审核完成` / `Phase 1 最终审核`
  四种写法并存；`审核完成` 与 `裁决同步` 混用）。
  **这是**历史遗留的**表述不一致，不影响语义**（都表示"已冻结"）——
  本轮**只报告、不修改**（指令要求只读扫描）。
  **建议**：留待下次触及 §9 时统一为 `FROZEN (Phase X 审核完成)`；**不在本阶段动**。

### 5.3 与开放项清单的交叉核对

`docs/architecture.md` §10.1–§10.8 的开放项与 §9 的裁决**逐条可对照**：
D-054 明确"关闭 2 项、延期 2 项"，其四项（`P3B3C-O-1`/`O-3` 关闭，
`P3B1-O-1`/`P3B3C-O-2` 延期）在 §10.8 状态表中**均已同步**。
**未发现"裁决已冻结但开放项仍标未决"或反之的悬空条目。**

---

## 6. 本阶段合规声明

| 约束 | 状态 |
|---|---|
| 不新增控制算法 | ✅ 未新增 |
| 不修改 controller | ✅ `git diff` 为空 |
| 不修改 mixer | ✅ `core/mixer/**` 未动 |
| 不进入 altitude / position | ✅ `control.altitude`/`control.position` 仍为 `null` |
| 只修改 docs | ✅ 新增本文件 + `docs/architecture.md` 一行 D-055 |
| 不新增依赖 | ✅ `pyproject.toml` 未动 |
| 不硬编码参数 | ✅ 本文件仅为文档 |
| controller 不读 YAML / 不依赖 `ParamLoader` | ✅ 由 §3.1-B 测试持续钉住 |

**复现命令**

```bash
python -m pytest -q                    # 538 passed
python -m ruff check .                 # All checks passed!
python -m mypy                         # Success: no issues found in 40 source files
```

---

## 7. 本阶段开放项

| ID | 事项 | 裁决 |
|---|---|---|
| `P3B3D-O-1` | ADR 状态列**阶段标注粒度不统一**（§5.2） | ⏳ **已延期（审核裁决）**：转**后续文档维护**处理，**不阻塞 Phase 4** |
| `P3B3D-O-2` | `README.md` 测试数过时（288 → 538） | ⏳ **未授权修改**：需显式指令 |
| `P3B3D-O-3` | `regression` 标记**已声明但 0 项** | ⏳ Phase 6 建立回归基线 |
| `P3B3D-O-4` | §3.2 中"大角机动"与"饱和工况"的闭环证据 | ⏳ Phase 6 工况表 |
| `P3B3D-O-5` | 参考项目证据等级停留在【S】（无钉住提交） | ⏳ 受网络限制，暂不可提升 |

---

## 8. 审核结果（本轮）

| 项 | 结论 |
|---|---|
| 本文件 | ✅ **接受**（`control_baseline_release.md`） |
| **D-055** 登记 | ✅ **有效** |
| ADR `D-001…D-054` 审计结果 | ✅ **接受**（含"D-034/D-045 的 `\|` 为正确转义、非表格损坏"这一排除结论） |
| Phase 3B 控制基线 | ✅ **冻结 —— Phase 3B 完成** |

**关闭**：无（0 项）。

**延期**：`P3B3D-O-1`（ADR 状态列阶段标注统一）→ **后续文档维护处理**，**不阻塞 Phase 4**。

**保持**：controller 不改 · mixer 不改 · `AllocationFeedback` 不改 · 不进入 altitude/position。

> **下一阶段路径**：进入 Phase 4 **前**，先执行 **Phase 4 接口设计**；
> **不得直接编码** altitude/position。
