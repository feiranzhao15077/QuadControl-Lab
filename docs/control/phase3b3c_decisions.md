# Phase 3B-3c 决策记录：最小闭环验证层

> **状态: FROZEN (Phase 3B-3c 交付即验证层冻结；裁决同步完成)**
> 文档版本: `0.2.0` ｜ 阶段: **Phase 3B-3c — Minimal closed-loop verification**
> 基线: `HEAD = 926742e`（Phase 3B-3c）+ D-033…D-053
> 上游依据: [`attitude_controller_design.md`](attitude_controller_design.md)（AT-*）·
> [`rate_controller_design.md`](rate_controller_design.md)（RC-*）·
> [`phase3b3b3_decisions.md`](phase3b3b3_decisions.md)（D-052 编排边界）·
> [`../validation_plan.md`](../validation_plan.md)（S-37 / M-06 / S-41 / S-42）·
> [`../architecture.md`](../architecture.md) §2（A1/A2/A5）§5.1（F1–F7）
>
> **交付物**：`experiments/closed_loop_verification.py`（最小闭环入口 + 记录）·
> `experiments/__init__.py` · `tests/physics/test_closed_loop_attitude.py`（20 项）。
> **未修改** `core/**`、`configs/**`、`controllers/**`、`simulation/**`；
> **未实现** altitude/position；**未修改**任何控制律。
> 本阶段裁决登记为 `docs/architecture.md` 的 **D-053**（交付）与 **D-054**（裁决同步）。
>
> **📌 裁决同步（本轮，`R3B-O` 编号空间见各自文档）**
>
> | 开放项 | 裁决 |
> |---|---|
> | **P3B3C-O-1** | ✅ **关闭**：**RK4 仅用于验证**（verification-only）。Phase 6 的 `simulation/integrator` 必须**独立**实现，**不得**把本文件的循环提升为正式积分器 |
> | **P3B3C-O-3** | ✅ **关闭**：`to_rows()` **被接受为 Phase 6 日志基线**，但**不是冻结的最终 schema**（字段可增删，须在 Phase 6 走 ADR） |
> | **P3B1-O-1** | ⏳ **延期**：惯量**统一组合入口暂不决定**，保持"由验证层注入"（现状不变） |
> | **P3B3C-O-2** | ⏳ **延期至 Phase 6**：饱和 + 分配失败的**工况级**测试（契约级已覆盖） |
>
> **冻结禁止（在进入 altitude/position 之前）**：**不得修改** controller、`mixer`、
> `AllocationFeedback` 契约。即 D-033 / D-034 / D-038 / D-041 / D-052 / D-053 全部保持原样。

---

## 1. 本阶段只增加了四样东西（与指令逐条对应）

| 指令要求 | 交付 |
|---|---|
| **验证入口** | `ClosedLoopVerification`——把 `attitude → rate → wrench → allocate → motor → dynamics → state` 接成一个可运行的环，`run(...) -> ClosedLoopLog` |
| **测试夹具** | 模块级 `params` / `release_run` 夹具；`released_at(axis, angle)` 构造纯单轴释放初态；`level_reference()` |
| **解析验证** | `tests/physics/test_closed_loop_attitude.py` 20 项：衰减单调性、**符号链**、**矩臂合成 vs 冻结混控矩阵**、混控/电机往返、四元数健康、失败契约、确定性 |
| **必要日志** | `ClosedLoopStep`（逐控制周期，含分配器的**原始报告**）· `ClosedLoopLog.failures` · `to_rows()`（扁平标量行，含 D-028 所需四字段中的三项） |

**没有**实现 altitude / position；**没有**修改控制律、mixer 或 core；**没有**新增
闸门公式的替代实现——所有物理与控制都**调用**已冻结的入口，只是把它们接起来。

---

## 2. 为什么闭环只能放在 `experiments/`（L5）

架构规则 **A5** 允许 `tests/` 与 `experiments/` 依赖**任何**层；
`simulation/` 位于控制层**之下**（L4），若把闭环放在那里，它会反过来依赖
`controllers/` —— 直接违反 A1/A2。

因此归属判定如下（**VC-1**）：

| 关注点 | 归属 | 本阶段是否实现 |
|---|---|---|
| 编排（顺序 / `dt` / 状态读取 / 反馈回流） | `controllers/pipeline.py`（L3，D-052） | ❌ 已存在，**未改动** |
| 分配 | `core/mixer`（L2） | ❌ 已存在，**未改动** |
| 推力/力矩 | `core/motor`（L2） | ❌ 已存在，**未改动** |
| 状态方程 | `core/dynamics`（L1） | ❌ 已存在，**未改动** |
| **时间推进（积分器）** | **`simulation/integrator`（L4，Phase 6）** | ⚠️ 本阶段**不实现**产物级积分器；验证层内**本地** RK4 |
| 场景编排 + 记录 | `experiments/`（L5） | ✅ 本阶段交付 |

### VC-2 — 关于验证层内的那个 RK4：它是什么，不是什么

验证层必须推进时间，否则无法闭环；但正式积分器属 L4/Phase 6。取舍如下：

* 该 RK4 **只**评估冻结的状态方程 `ẋ = f(x)`（D-17/C-19），**不含任何四旋翼物理假设**；
* 它实现**已冻结**的四元数再归一化策略（`renormalise_quaternion: true`，S-2），
  并把**归一化前**的模长偏差记入 `QuaternionHealth`（M-06 要求的可观测量）；
* 它是**验证层本地**的、最小的（定步长、零阶保持、无自适应）；
* **它不是** `simulation/integrator` 的实现，也不得被当作 Phase 6 的起点：
  Phase 6 需要的是可复用的纯步进函数 + 与 `simulation_params.yaml` 的全部契约对齐。
* **✅ 已裁决（同步任务，`P3B3C-O-1` 关闭）**：**RK4 仅用于验证**（verification-only）。
  Phase 6 的 `simulation/integrator` 必须**独立实现**；**禁止**把本文件的循环
  提升为正式积分器。该裁决使"顺手提升"从"不建议"变成**被明文禁止**，
  并已在本文件与该模块的 docstring 中同时写明。

### VC-3 — 关于 `total_thrust_N`：验证层不发明推力

环内的 `T` 取自**物理平衡** `T = m·g`（不是夹具的合成 `kT` 推导值）。
把夹具的 `kT` 代入会得到与该参数集不匹配的工作点（合成 `kT` 与合成质量并非同一架飞机），
那是**验证层的错误**而非模型的错误。该选择在测试中被固定（`test_round_trip__the_delivered_thrust_...`）。

### VC-4 — 关于矩臂：由 `rotor_forces` 复合，而非读回 `achieved_wrench`

`core/motor.rotor_forces` 返回**逐旋翼推力**与**带符号偏航反扭矩**，不返回复合力矩
（其 dataclass 明确如此）。因此验证层按冻结公式复合：

```
τ = Σ_i r_i × (T_i ẑ_b) + Σ_i τ_z,i   ⇒   τ_x = Σ y_i T_i ,  τ_y = −Σ x_i T_i ,  τ_z = Σ τ_z,i
```

**为什么不直接读 `AllocationResult.achieved_wrench`**：读回是"相信分配器的自述"。
从**实际交付的旋翼力**复合，才可能发现"分配器的自述与实际不一致"——
这正是闭环验证应当暴露的差异。测试
`test_round_trip__the_moment_arm_composition_matches_the_mixing_matrix` 同时证明
本层的复合与冻结混控矩阵的第 2/3 行**一致**，即验证层没有引入自己的矩臂错误。

---

## 3. 闭环实测结果（冻结基线参数集）

释放条件：初态绕 `+x_b` 偏 5°、零角速度、参考为水平；`duration_s = 2 s`；
`dt_physics_s = 0.001`、`dt_control_s = 0.01`（10 子步/周期，均由 D-035 派生）。

| 量 | 实测 |
|---|---|
| 周期数 / 物理步数 | 300 / 3000 |
| 姿态误差 `\|e_att\|` | `8.72e-2` → **`1.26e-4`**（衰减 ~700×） |
| 单调性 | **逐周期不增**（无正反馈） |
| 角速度 `ω_x` | 首周期 `< 0`（恢复方向），末值 `≈ −1.2e-3 rad/s`（速率环积分仍在收尾） |
| 未激励轴 | `ω_y = ω_z ≈ 0`（量级 `1e-17` 以下） |
| 分配失败 | **0** |
| 饱和标志 | 无（本工况未触及 `u_max`） |
| 四元数漂移（归一化前） | `2.2e-16` —— 远低于告警阈值 `1e-10` |
| 四元数漂移（归一化后） | `1.1e-16` |
| 运行耗时 | 3000 物理步约 1.3 s |

> **解读**：残差角速度比姿态误差衰减得**慢**，这是 D-036 的直接后果——
> 姿态环无积分，稳态精度的收尾由**速率环的积分项**承担（AT-28）。
> 闭环实测因此**正面印证**了"姿态环无积分不损静态度"这一冻结论证。

---

## 4. 解析验证清单（20 项，逐条锚定冻结公式）

| 测试组 | 断言 | 锚定 |
|---|---|---|
| 闭环收敛 | 误差衰减到 `1e-2` 相对带内且 `< 1e-3`；**逐周期单调不增** | AT-19 符号链 / D-036 |
| 方向正确 | 首周期 `τ_x < 0`（与偏置反向）；`ω_x` 全程同一符号且收敛 | AT-19、D-16a |
| 未激励轴 | `ω_y = ω_z = 0`（单轴释放） | C-19 / D-12 |
| **混控↔电机往返** | `allocate` 后经 `wrench_from_rotor_speed_squared` 复原请求（`rtol=1e-9`） | **X-12 与 X-6 互逆（S-42 精神）** |
| **矩臂一致性** | 本层复合的 `τ_xy` 与冻结 `A` 的第 2/3 行一致 | **D-15 / D-16 / X-7** |
| 推力通路 | 每个周期记录的 `T` 等于 `m·g` | RC-8 / VC-3 |
| 交付力矩 = 分配自述 | 逐周期 `torque_Nm == achieved_wrench.torque_body_Nm` | FP-3 / S-42 |
| 四元数健康 | 归一化后偏差 `0`；归一化前 `< 1e-10`（大角工况 `< 1e-13`） | **S-2 / M-06 / S-41** |
| **失败契约** | 不可实现请求返回 `AllocationFailure`、**无 `achieved_wrench`**、**无转速字段** | **AS-4 / D-024 / S-35** |
| 失败后积分 | 失败步 `ξ` **逐分量位相等**（冻结而非清零） | **D-028 / RC-AW4 / S-37 ①** |
| 失败不修需求 | 失败步 `Wrench.total_thrust_N` 不变、置 `ALLOCATION_FAILED` | **FB-4 / NF-1 / S-37 ④** |
| 确定性 | 两次运行的状态/积分/力矩**逐位相同** | P6 |
| 时间来源 | `time_s == index · dt_control_s`，无墙钟 | `forbid_wall_clock` |
| 分层与越界 | 验证层必须**调用** `allocate`/`state_derivative`/`rotor_forces`；不得含增益名、`ParamLoader`；不得出现外层环名称 | A1/A2/A5、D-038 |

> **S-37 的现状**：①（失败步不累积）与 ④（不隐藏、不 clip、不自动终止）
> 现已**有可执行证据**；③（实验层记录 `timestamp` / `requested_wrench` /
> `raw allocation` / `failure_reason`）中三项已进 `to_rows()`，
> 但**完整四字段留痕仍待 Phase 6** 的正式实验层。

---

## 5. 与冻结约束的逐条一致性

| 约束 | 本阶段如何遵守 |
|---|---|
| **D-033** `controller → wrench → mixer` | 环内顺序即此；验证层不做任何补偿、不改 `w` |
| **D-034** `AllocationFeedback` | 由**真实** `allocate` 结果构造并回灌；失败时原样上报，不缓存、不改写 |
| **D-038** 注入、不读配置 | 验证层接收已装载的 `params`；两条环仍**注入**构造；**惯量组合只在此处发生一次**，并明示这是 D-038 指的"调用方/夹具"（`P3B1-O-1`） |
| **D-041** `AttitudeCommand` | 由编排层原样传递，验证层不重构 |
| **D-052** 编排边界 | **未改动** `controllers/pipeline.py`；`dt` 仍由本层**显式传入并受其校验** |
| 不改控制律 / mixer / core | `git diff` 对 `core/`、`configs/`、`controllers/`、`simulation/` 为空 |
| 不实现 altitude / position | 声明式测试断言**可执行代码**中不出现外层环名称 |

---

## 6. 开放项（本阶段新增）

| ID | 事项 | 状态 / 建议 | 影响 |
|---|---|---|---|
| **P3B3C-O-1** | 验证层内 RK4 与未来 `simulation/integrator` 的关系 | ✅ **已裁决（同步任务）**：**RK4 仅用于验证**（verification-only）。Phase 6 必须**独立**实现正式积分器并与 `simulation_params.yaml` 全契约对齐；**禁止**把本文件的循环提升为正式积分器 | Phase 6 的起点与复用边界 |
| **P3B3C-O-3** | `to_rows()` 的字段集是否即为实验层日志 schema | ✅ **已裁决（同步任务）**：**接受为 Phase 6 日志基线**，**但非冻结的最终 schema**——字段可增删，正式 schema 仍属 Phase 6（O-7 未决），变更须走 ADR | 日志兼容性 |
| **P3B1-O-1** | 惯量组合点的最终归属 | ⏳ **延期（同步任务）**：**统一组合入口暂不决定**，**保持验证层注入**（现状不变）。验证层继续作为 D-038 所指的"调用方/夹具" | 与 `P3B3B3-O-1` 同源 |
| **P3B3C-O-2** | 闭环工况是否应覆盖**饱和 + 分配失败**（`u_max` 与不可实现请求） | ⏳ **延期至 Phase 6**：契约级已覆盖（见 §4 的 S-37 ①②④），**工况级**覆盖需要外环或极端初始条件 | 验证覆盖度 |
| **P3B3C-O-4** | 是否提供指标计算（上升时间/超调/RMSE 等） | ⏳ **本阶段不做**（`validation_plan.md` §4.2 的指标属 Phase 6） | 性能评估 |
| **P3B3C-O-5** | 闭环测试的运行时间（约 1.3 s / 3000 步）是否需缩减 | ⏳ 现状：模块级夹具共享一次运行；全量 538 项约 24 s | CI 时长（O-10） |
| **R3B-O-11 / R3B-O-6…O-8 / P3B3B3-O-1…O-5** | 见各自决策文档 | ⏳ 仍未裁决 | —— |

---

## 7. 下一步（**不属本阶段**）

闭环已能跑通并产出证据，但**本阶段明确不做**：

1. **altitude / position 环**（Phase 4）：加入后本验证层将能测试完整级联，
   并首次具备"工况级饱和与失败"的可构造性（`P3B3C-O-2`）；
2. **正式积分器 `simulation/integrator`**（Phase 6）：与 `simulation_params.yaml`
   全契约对齐的纯步进函数（VC-2 的边界不得被跨越）；
3. **实验层场景与指标**（Phase 6）：场景清单、指标纯函数、`results/` 产物、
   `tests/regression/` 黄金基线，以及 S-37 ③ 的完整四字段留痕；
4. **验证条目编号登记**（`P3A-O-5` / `P3B1-O-8` / `P3B2-O-7`）——本阶段新增的
   20 项闭环断言同样需要一个正式编号空间。

> **本阶段在此停止。** 最小闭环（attitude → rate → mixer → motor → dynamics）
> 已可运行、可记录、可解析验证；未实现 altitude/position，未修改控制律或 mixer。
