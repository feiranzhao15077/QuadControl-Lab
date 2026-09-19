# Phase 3A 审核裁决记录 (Phase 3A Decision Record)

> **状态: FROZEN (Phase 3A 审核通过)**
> 文档版本: `1.0.0` ｜ 阶段: **Phase 3A — Attitude Control Interface Design（审核完成）**
> 基线: `HEAD = 67abea4`（`config: freeze baseline quadrotor parameters`，Phase 2.6）
> 上游依据: [`attitude_control_interface.md`](attitude_control_interface.md)（接口冻结稿）、
> [`../architecture.md`](../architecture.md) §9（ADR Log）§10.4（Phase 3A 裁决同步）
>
> **本文件是 Phase 3A 五项裁决的权威记录。** 它**不实现**任何控制代码，
> **不进入** Phase 3B，并且**不修改** `core/`、`configs/*.yaml`、`controllers/` 中的任何内容。
> 五项裁决同时登记为 `docs/architecture.md` 的 **D-033…D-037**。

---

## 1. 裁决索引

| # | 指令事项 | 冻结对象 | 本文条款 | ADR | 接口文档条款 |
|---|---|---|---|---|---|
| ① | 前馈项归属与位置 | controller 侧；`controller → wrench → mixer`；mixer 禁做控制补偿 | **P3A-1** | **D-033** | AC-11 |
| ② | anti-windup 接口 | `AllocationFeedback`（六字段最小集） | **P3A-2** | **D-034** | §6 / AC-17…AC-22 |
| ③ | 控制周期参数 | 不新增 `simulation_params` 键；`dt_control_s` 由 `control_rate_hz` 派生 | **P3A-3** | **D-035** | §7 / AC-23、AC-24 |
| ④ | 姿态环积分项 | 无积分姿态环；积分补偿仅在 rate controller | **P3A-4** | **D-036** | AC-16、AC-19 |
| ⑤ | `control` 参数结构 | 结构冻结、数值保持 `null`；Phase 3B 填值 | **P3A-5** | **D-037** | §9 / AC-35…AC-39 |

**编号消歧（重要）**：`attitude_control_interface.md` §13 的开放项编号 **`P3A-O-1…P3A-O-7`**
与 `architecture.md` §10.1 的历史 `O-1…O-8`（Phase 1 已解决项：参数装载器落盘位置、
数值方法配置归属、状态向量布局…）**编号相同但内容完全不同**。引用时必须带 **`P3A-`** 前缀。
本文一律使用限定形式。

---

## 2. P3A-1 — 前馈项归属与位置（对应 ADR **D-033**，冻结 AC-11）

### 2.1 裁决文本

1. **归属**：一切**控制补偿 / 前馈项**属于 **controller 侧**。
   包括但不限于：陀螺力矩补偿 `−ω_b × (I ω_b)`、参考模型加速度前馈、
   悬停推力前馈、速率前馈、任何用于"补偿模型已知项"的加性项。
2. **位置**：固定在链路
   ```
   controller  →  wrench  →  mixer
   ```
   即：前馈**在控制器内计算**，并**显式叠加进 `Wrench`**，**先于分配**发生。
3. **禁止**：`core/mixer` **不得**实现任何控制补偿。
4. **可观测性**：前馈项必须**可关闭**（可独立禁用）且**可观测**（可取出供日志与验证）。

### 2.2 `mixer` 允许与禁止的边界（本裁决的精确化）

| | 内容 |
|---|---|
| ✅ **允许（`core/mixer` 的全部职责）** | `w → n` 的**逆映射** `n⁰ = A⁻¹w`（公式 X-12）；SA-3 全局缩放（公式 X-22/X-23、D-021）；可行域判定与 `AllocationFailure` 返回（D-024）；容差吸附（CL-3）。即：**纯分配数学**。 |
| ❌ **禁止（D-033）** | 任何形式的**控制补偿**：陀螺力矩项、前馈增益项、积分/微分项、姿态或速率误差反馈、参考整形、偏航权重以外的控制器逻辑、为"让指令变得可实现"而改写 `w`（后者本已被 FB-4 禁止）。 |

### 2.3 依据

* 上游冻结：`mixer_model.md` §1（"明确不做：控制律（属 `controllers/`）"）、
  §6.4 FB-1…FB-4（不改 `w`）、§6.5（分配器只检测并返回）。
* `architecture.md` 规则 A4（控制器不依赖 `core/dynamics` 积分细节）与
  F2/F3（控制器输出抽象物理量，旋翼级指令只由 `mixer` 产生）。
* 本文裁决把 `mixer_model.md` §7 的开放项 **MI-3**（"前馈在分配前还是分配后叠加"）
  **收敛为已冻结**（形式化登记待办，见 §5）。

### 2.4 直接后果

1. `controllers/rate` 的输出 `Wrench` 是**唯一**进入 `mixer` 的控制量；`T` 与 `τ` 的
   每个分量都已在控制器侧定稿，分配器不得再叠加任何项。
2. 陀螺力矩补偿若在 Phase 3B 引入，实现位置是**速率环内部**，且必须可由参数/开关关闭。
3. 若将来出现"分配器需要物理模型补偿"的需求，**必须走 ADR**——它属于本裁决的破坏性变更。

---

## 3. P3A-2 — anti-windup 接口（对应 ADR **D-034**，冻结 AC-17；闭合 MI-8 / N-12）

### 3.1 裁决文本

以 **`AllocationFeedback`** 作为**分配器 → 控制器**的抗积分饱和接口。该对象
**必须包含**下列六个字段，构成**最小不可裁剪集合**：

| 字段 | 类型 | 单位 | 语义 | 失败时的取值 |
|---|---|---|---|---|
| `allocation_ok` | `bool` | — | 上一步分配是否成功（`True` = `AllocationResult`） | `False` |
| `alpha` | `float` | — | 上一步 SA-3 缩放因子 `α*`（公式 X-22/X-23）；`1.0` 表示原样实现 | `1.0`（**不得**用 `alpha` 判断成功与否） |
| `requested_wrench` | `Wrench` | N / N·m | 上一步请求（`T` 沿 `+z_b`，`τ` 在 Body FLU） | 必填（原样带回） |
| `achieved_wrench` | `Wrench \| None` | N / N·m | 上一步实际兑现 `A·n`；`status="scaled"` 时**不等于**请求 | `None`（**禁止**伪造为 0 向量） |
| `failure_reason` | `str \| None` | — | `NEGATIVE_COMPONENT` / `ZERO_COMPONENT_BELOW_IDLE_FLOOR` / `EMPTY_SCALING_INTERVAL` | 对应枚举值；成功时为 `None` |
| `step_index` | `int` | — | 分配对应的仿真步序号 | 必填（**禁止**墙钟时间） |

**构造入口**：`AllocationFeedback.from_result(result, *, step_index)`，`result` 为
`AllocationResult | AllocationFailure` 联合类型（AS-4 的联合返回被如实保留）。

### 3.2 语义冻结（与 AC-19…AC-22 同义）

1. `allocation_ok is False` ⇒ **冻结**全部积分累积项，**保持**上一有效值（**不清零、不衰减**）。
2. `allocation_ok is True` 且 `alpha < 1` ⇒ **条件积分**：累积是否更新必须由 `alpha` /
   `achieved_wrench` **显式判定**，禁止无条件累加。具体判据属 Phase 3B（`P3A-O-7`）。
3. `feedback is None`（闭环首步 / 单元测试直调）⇒ 视为**未确认**：允许计算但**冻结累积**，
   直到第一次有效 `AllocationFeedback` 到达。
4. **禁止**用固定积分限幅代替饱和感知机制（N-18/N-10）。
5. **载体为连续量**：不得只传布尔（采纳 `controller_design_reference.md` **A-01**，
   即 PX4 自身 TODO 所指方向）；`allocation_ok` 作为派生便捷标志保留，非唯一信息通道。
6. **时序**：第 `k` 步控制器消费第 `k−1` 步分配结果（公式 X-25 "上一帧"语义）。
7. 控制器**只读**该对象；**禁止**改写 `Wrench`、**禁止**改写参考量后当作原需求（FB-4）。

### 3.3 与既有冻结的关系

* **超集关系**：D-034 是 `mixer_model.md` §6.5.2 公式 X-25 的**语义超集**——
  `allocation_ok: bool` 的语义完整保留，新增 5 个字段均为**附加信息**，
  不改变任何既有禁令（FB-1…FB-4、NF-1…NF-3）。
* **闭合项**：本裁决关闭 `mixer_model.md` §7 **MI-8** 与 `architecture.md` §10.3 **N-12**。
* **适用范围收敛**：因 **D-036（姿态环无积分）**，`AllocationFeedback` 的**唯一必需消费方**
  是 `controllers/rate`；姿态环**不需要**该通道（见 §5 P3A-4）。

### 3.4 明确不在本裁决内

* ❌ 不实现 `AllocationFeedback`（Phase 3A 无任何代码产出）。
* ❌ 不确定条件积分的具体判据（`P3A-O-7`，属 Phase 3B 算法设计）。
* ❌ 不确定控制器内部状态的观测 API 形状（A-03 要求已冻结，形状属 Phase 3B）。

---

## 4. P3A-3 — 控制周期参数（对应 ADR **D-035**，关闭 **P3A-O-2**）

### 4.1 裁决文本

1. **不**在 `configs/simulation_params.yaml` 中新增任何 `control` 子步参数
   （不加 `control_substeps`、`dt_control_s` 之类键）。
2. 控制周期由已存在的 `control_rate_hz` **派生**：
   ```
   [公式 P3A-A]   dt_control_s = 1 / control_rate_hz        （派生量，不存储）
   [公式 P3A-B]   子步数 = control_rate_hz · dt_physics_s    （派生量，不存储）
   ```
   当前基线取值：`control_rate_hz = 100.0 Hz`、`dt_physics_s = 0.001 s`
   ⇒ `dt_control_s = 0.01 s`、每控制步 **10** 个物理子步。
3. 控制器**不**读文件：只接收显式 `dt_control_s` 入参（规则 A7）；
   输出在一个控制周期内**零阶保持**，由驱动层在物理子步上重复下发（AC-24）。

### 4.2 为什么 `baseline_id` / `schema_version` **不变**

* `simulation_params.yaml` 的 `meta.baseline_id = "sim-baseline-1"` 的 bump 条件是
  **任何值被改动**（N-6 / D-026）。本裁决**没有改动该文件的任何值**，只澄清一个**已存在**
  的键如何被使用 ⇒ **不触发 bump**，`schema_version` 保持 `"1.0.0"`。
* 若将来确需新增键（例如控制子步数入文件），则必须 bump `baseline_id`
  并按 §8 变更流程走 ADR。

### 4.3 依据

* `parameter_management.md` §6：**派生量不存储**（悬停转速、混控矩阵、总推力上限…同类）。
* `architecture.md` §7：步长由 `simulation_params.yaml` 指定，**不得**写在代码里。
* `simulation_params.yaml` 自身的 `baseline_revision_notes`：
  `"control_rate_hz: 100 Hz assumed; must match the controller implementation in Phase 2"` ——
  本条裁决确认该速率是控制周期的**唯一权威来源**，控制器实现必须与之对齐。

---

## 5. P3A-4 — 姿态环无积分（对应 ADR **D-036**，关闭 **P3A-O-6**）

### 5.1 裁决文本

1. `controllers/attitude` **不使用积分项**——采用**无积分姿态环**（PD + 参考模型；
   具体结构选型属 Phase 3B）。
2. **积分相关补偿仅允许在 `controllers/rate` 设计中**。
3. 因此 `AllocationFeedback`（P3A-2）**无需路由到姿态环**；anti-windup 的**唯一实现点**
   是速率环。
4. 姿态环仍**必须**持有并暴露自身内部状态（参考模型状态、饱和标志等）以供
   **A-03 / S-37** 观测；这些状态**不得**并入 `QuadState`（CF-5 / D-014）。

### 5.2 对 AC-16 的修正（本裁决取代接口文档的备选分支）

`attitude_control_interface.md` AC-16 原文允许"若姿态环自身持有累积状态，则需由速率环回传
同一 `AllocationFeedback`"。**本裁决取消了该分支**：姿态环无积分 ⇒ 无累积 ⇒ 无该通道需求。
AC-16 中速率环与实验层的结论**不变**。

### 5.3 依据与收益

| 依据 | 内容 |
|---|---|
| 验证面最小 | S-37（上层失败处置契约）的验证只需覆盖速率环，无"两处积分"的组合爆炸 |
| 与 D-028 兼容 | D-028"失败步禁止继续积分累积"的约束现在**仅**落在速率环，语义单一、无歧义 |
| 与 A-02 一致 | `controller_design_reference.md` §7.1 A-02 建议的非线性姿态控制 + 二阶参考模型本身**不带积分项**（参考模型整形设定并给出速率前馈） |
| 无内部积分 ⇒ 无 windup | 无积分即无积分饱和问题，"无积分姿态环"是最强的 anti-windup |

### 5.4 明确不在本裁决内

* ❌ 不选型姿态环控制律（非线性四元数控制 vs 其他）——Phase 3B。
* ❌ 不确定参考模型的带宽/阻尼数值——Phase 3B（键名归属已由 AC-37 冻结为 `control.attitude.*`）。
* ❌ 不实现速率环积分项与 anti-windup——Phase 3B。

---

## 6. P3A-5 — `control` 参数结构冻结、数值保持 `null`（对应 ADR **D-037**，关闭 **P3A-O-4**）

### 6.1 裁决文本

1. **结构冻结**：`configs/quad_params.yaml` 的 `control` 分组维持现行形状——
   `rate` / `attitude` / `altitude` / `position` / `limits{max_tilt_rad, max_thrust_N}`，
   与 `core/params/schema.py` 的 `ControlParams` **逐字段一致**。
   **不新增键、不改名、不改单位语义。**
2. **数值保持 `null`**：`rate` / `attitude` / `altitude` / `position` / `limits.*` 全部继续为 `null`。
3. **V1 行为确认**：`null` 为硬错误 ⇒ 当前装载器**正确拒绝**任何闭环运行。
   这是**有意的阻塞**，不是缺陷；它保证"没有增益就没有实验结论"。
4. **填值时机**：**Phase 3B**（控制器设计完成后）。填值属**破坏性 schema 变更**：
   需提升 `quad_params.yaml` 的 `meta.schema_version`（当前 `"2.2.0"`）、
   更新 `meta.confirmed_by` / `confirmed_at`、清理 `meta.pending_items`、并新增 ADR
   （`parameter_management.md` §8）。
5. **本裁决不改动任何 YAML 文件。**

### 6.2 归属判据（本次重申，落实 D-032 Q-2）

`attitude_control_interface.md` §9.1 的三条判据（AC-35…AC-39）：

| 判据 | 归属 |
|---|---|
| 是飞行器的物理事实？ | `quad_params.yaml` 物理分组（`body`/`frame`/`motor`/`environment`），控制层**只读** |
| 是必须固定才能复现的**数值方法**选择？ | `simulation_params.yaml`（步长、积分器、种子、浮点类型、日志、再归一化策略） |
| 是**控制设计与调参结果**？ | **`quad_params.yaml` 的 `control` 分组**——**即使带频率量纲**（`ω_n [rad/s]`、`ζ`、`yaw_weight`） |

> **关键点**：二阶参考模型的带宽/阻尼**带时间量纲，但属控制设计**，
> 因此留在 `control.attitude.*`，**不进** `simulation_params.yaml`（D-032 Q-2 的直接落地）。
> 该判据同时使 **V14**（键空间不得重叠）在控制层**无需跨文件不变量**。

### 6.3 拟定键名（**待 Phase 3B 确认后落盘；本次不写入 YAML**）

| 键（提议） | 单位 | 归属 | 备注 |
|---|---|---|---|
| `control.attitude.kp_att` | 1/s | control | 姿态误差 → 角速度参考 |
| `control.attitude.kd_att` | 无量纲 | control | 与速率环增益配合，避免双重阻尼 |
| `control.attitude.reference_model_omega_n_radps` | rad/s | control | 参考模型带宽（D-032 Q-2） |
| `control.attitude.reference_model_zeta` | 无量纲 | control | 参考模型阻尼比 |
| `control.rate.kp_rate` | N·m·s/rad | control | 速率误差 → 力矩 |
| `control.rate.ki_rate` | N·m/rad | control | 速率积分 → 力矩（**唯一**允许的积分项，D-036） |
| `control.rate.kd_rate` | N·m·s²/rad | control | 速率微分 → 力矩 |
| `control.rate.yaw_weight` | 无量纲 `(0,1]` | control | A-06：降低 `NEGATIVE_COMPONENT` 发生率 |
| `control.rate.integral_limit_*` | 同对应积分量 | control | 与 D-034 第 4 条配合（**不得**代替饱和感知机制） |
| `control.limits.max_tilt_rad` | rad | control | schema 已存在（`null`） |
| `control.limits.max_thrust_N` | N | control | schema 已存在（`null`） |

> ❌ **注意**：上表**不含** `control.attitude.ki_att`。因 **P3A-4 / D-036**，
> 姿态环无积分项 ⇒ 不新增该键。若 Phase 3B 有异议，必须走 ADR 修订 D-036。

---

## 7. 一致性核对（Phase 3A 裁决同步自检）

| 检查项 | 结果 |
|---|---|
| 是否改动 `core/**` | ❌ 未改动 |
| 是否改动 `configs/*.yaml` | ❌ 未改动（`control.*` 仍为 `null`；`simulation_params.yaml` 零改动） |
| 是否产生控制代码（`controllers/**/*.py`） | ❌ 数量仍为 **0** |
| 是否实现 PID / 控制律 / anti-windup | ❌ 无（`AllocationFeedback` 仅冻结接口） |
| 是否进入 Phase 3B | ❌ 未进入 |
| 是否与 D-024 / D-028 冲突 | ❌ 无冲突（D-034 为其语义超集；D-036 使约束更窄更清晰） |
| 是否与 D-032 Q-2 冲突 | ❌ 一致（参考模型参数仍在 `control`，D-037/§6.2 重申） |
| 是否与 N-6 / D-026 的 baseline bump 规则冲突 | ❌ 一致（D-035 未改任何值 ⇒ 不 bump） |
| 是否与 CF-5 / D-014（13 维状态）冲突 | ❌ 无（控制器内部状态不入 `QuadState`） |
| 本次改动的文件 | `docs/architecture.md`（ADR/开放项/路线图同步，纯文档）、
新增 `docs/control/phase3_decisions.md`、`docs/control/attitude_control_interface.md` 状态更新 |

---

## 8. 尚未裁决 / 后续待办（引用时必须带 `P3A-` 前缀）

| 编号 | 事项 | 现状 | 归属 |
|---|---|---|---|
| **P3A-O-1** | 姿态参考向量（`state_definition.md` SD-1）的**正式冻结登记** | 语义已由 D-033 所属设计冻结为 `(q_ref_wb, ω_ref_ff)`；`state_definition.md` §8.2 的 SD-1 行**尚未**由负责人在该文件内标记为已解决 | 负责人 / 后续文档同步 |
| **P3A-O-3** | `mixer_model.md` §7 **MI-3** 的形式化登记 | 语义已由 **D-033 冻结**；`mixer_model.md` 的 MI-3 行仍标"⚠️ 未定" | 负责人 / 后续文档同步 |
| **P3A-O-5** | 新增验证条目编号（AC-7 / AC-14 / AC-18 对应测试） | 未分配；编号空间属 `validation_plan.md` | 负责人 |
| **P3A-O-7** | 条件积分判据（用 `alpha` 还是 `achieved_wrench` 逐通道） | 未定；接口已保证两者可用（D-034） | Phase 3B |
| **N-13** | `control.*` 数值 | 结构冻结（D-037），数值仍 `null` | Phase 3B |
| **N-7 / P-1** | `SimulationParams` 是否由同一装载器提供 | 仍未定（与 D-037 无关） | 接口层 |

---

## 9. 下一步（**不属本次交付**）

Phase 3B（Inner Loops Implementation）开始前的入口条件：

1. 负责人确认 `control.*` 拟定键名（§6.3），并决定 schema 提升版本号；
2. 速率环积分结构与条件积分判据（`P3A-O-7`）设计完成；
3. 遵守 D-033（前馈在 controller 侧、分配前叠加）、D-034（`AllocationFeedback` 六字段）、
   D-036（姿态环无积分：`controllers/attitude` 不得出现积分项）。

> **本阶段在此停止，等待审核。** 未实现任何控制代码，未进入 Phase 3B。
