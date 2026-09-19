# Phase 3B-3b-3 决策记录：Controller Pipeline Integration Boundary

> **状态: FROZEN (Phase 3B-3b-3 交付即边界冻结)**
> 文档版本: `0.1.0` ｜ 阶段: **Phase 3B-3b-3 — Controller pipeline boundary**
> 基线: `HEAD = 955c695`（Phase 3B-3b-2 同步）+ D-033…D-051
> 上游依据: [`attitude_controller_design.md`](attitude_controller_design.md)（AT-*）·
> [`rate_controller_design.md`](rate_controller_design.md)（RC-*）·
> [`phase3b3b1_decisions.md`](phase3b3b1_decisions.md)（CL-6…CL-10）·
> [`phase3b3b2_decisions.md`](phase3b3b2_decisions.md)（CL-11…CL-15）·
> [`../architecture.md`](../architecture.md) §2（A1/A2/A4）§5.1（F1–F7）
>
> **交付物**：`controllers/pipeline.py`（编排层，**不含任何控制律**）+
> `tests/unit/test_controller_pipeline.py`（39 项）。
> **未修改** `core/**`、`mixer`、`configs/**`；**未实现** altitude/position；
> **未新增**任何控制算法；**未改变** D-033 / D-034 / D-038 / D-041。
> 本阶段裁决登记为 `docs/architecture.md` 的 **D-052**。

---

## 1. 为什么需要这个边界（以及它不是什么）

两条环各自实现完毕后，**它们之间以及它们与分配器之间的时序还没有任何代码拥有**。
这类性质不会出现在任何单环测试里：

| 风险 | 为什么单环测试看不见 |
|---|---|
| 环的调用顺序反了 | 两个环各自都"通过"——顺序只在编排处存在 |
| `dt_physics_s` 被当成 `dt_control_s` 传入 | 两个环都只做"收到一个正数"，数值本身看不出问题 |
| `AttitudeCommand` 与速率环之间被塞进适配器 | 字段拷贝后值相等，单测全绿，但契约已漂移 |
| `AllocationFeedback` 被路由到姿态环 | 姿态环**没有累积可冻结**（D-036），它会静默忽略 |
| 反馈被缓存 ⇒ **多加一步延迟** | 分配契约已规定"上一步"（AC-22）；多一步不会被任何单测发现 |
| 编排层"顺手"改写失败时的指令 | D-028/NF-1 禁止；但改写后的值看起来仍然合理 |

**本模块不是控制算法**，它是把已冻结的两条环**按冻结顺序接起来**的那一层：

```
state, reference, T_cmd, dt, feedback(k-1)
    │
    ├─ 1. controllers/attitude  →  AttitudeCommand{ω_ref, α_ref}     (D-041)
    ├─ 2. controllers/rate      →  Wrench{T, τ}                      (D-022 / F3)
    │
    └─ 返回 Wrench；调用方另行 allocate → feedback(k) → 下一周期
```

---

## 2. 冻结的六项边界契约

### 2.1 调用顺序（**PB-1**）

**姿态环先、速率环后**，每次 `step` 各调用**恰好一次**。
反向不可表达：速率环的参考**就是**姿态环的输出（AT-38 / D-033）。
**测试**：`test_order__*`（3 项，用记录型替身断言调用序列）。

### 2.2 step 生命周期（**PB-2**）

一次 `step` = 一个控制周期，**只做三步**：读状态 → 两次环调用 → 返回记录。

| 明确**不做** | 归属 |
|---|---|
| 不调用 `allocate` | 调用方（L2/L4 边界） |
| 不积分、不推进时间 | `simulation/integrator`（Phase 6） |
| 不计算推力 | 外环（Phase 4） |
| 不读时钟 | 全平台 `forbid_wall_clock` |

**编排层自身不持有需要复位的状态**（只有周期计数器），因此**没有** `reset()` API。
**测试**：`test_lifecycle__*`（6 项）。

> **为什么不在这里调用 `allocate`**：`Wrench` **就是**分配器的输入（F2/F3）。
> 在 L3 里调用 L2 的算法会把"分配"与"编排"混为一层，并使本边界必须知道
> 分配器的可行域；而 `AllocationFeedback` 恰恰是**跨过这一步**回来的结构化报告
> （D-034），保持它在外侧让"一步延迟"成为**可见的调用参数**而不是隐藏的内部状态。

### 2.3 `dt` 传递方式（**PB-3**）

**`dt` 不在本层选择，也不在本层推导。** 速率环在构造时被注入其周期（D-035，
由 `control_rate_hz` 派生），本层**要求调用方显式给出 `dt_control_s` 并校验它**：

```
dt 必须 > 0 且有限，且 |dt − 速率环周期| ≤ 1e-9 · 周期
否则 PipelineStepError（拒绝该周期，且不推进计数器）
```

**为什么不"顺手用它"**：一个量的**唯一所有者**必须是注入点；若编排层覆盖或重算 `dt`，
时间就有了第二个来源——这正是参数纪律禁止的双数据源，只是换成时间维。
编排层的职责是把**错误的 `dt` 变成不可能悄悄通过**：`dt_physics_s`（1 kHz）与
`dt_control_s`（100 Hz）相差 10 倍，若被误传会同时错误缩放积分增量与微分项，
而输出**看起来完全合理**。

**测试**：`test_dt__*`（5 项，含 0.001 / 0.1 两个误导值、非正/非有限、拒绝后计数器不变、
以及只差浮点舍入时必须被接受）。

### 2.4 state 读取方式（**PB-4**）

**只读两个字段**：`attitude_wb`、`angular_velocity_body_radps`。

* **不写状态**（`QuadState` 为 frozen，数组只读）；
* **不转发** `position_world_m` / `velocity_world_mps`——它们属外环（Phase 4）与估计器（Phase 5），
  进入内环会让"控制器看到什么"变得不可审计（A-12）；
* **不由 `ω_b` 反推四元数**、**不由四元数差分造角速度**（RC-U10 / AT-31 禁止对参考差分）；
* 同一个 `ω_b` 同时供给两环（AT-5 / RC-7），且**只读一次**。

**测试**：`test_lifecycle__step_reads_only_attitude_and_body_rate`、
`test_lifecycle__step_never_writes_to_the_state`。

### 2.5 `AttitudeCommand` → RateController 的连接（**PB-5**）

**直接传递，不做任何适配**：断言的是**对象同一性**（`is`），不是字段相等。
若出现适配器（即使只是拷贝字段），说明两条契约之一已经漂移，
而对象同一性会让这种漂移**立刻**失败而不是"数值相等通过"。
**测试**：`test_order__the_attitude_command_reaches_the_rate_loop_unchanged`。

### 2.6 `AllocationFeedback` 回流位置（**PB-6**）

**只回流到速率环**，姿态环**不能**收到它（D-034 / AT-36：姿态环无累积可冻结）。
**原样透传、不做缓存**，因此分配契约规定的"上一步"语义（AC-22）被**原封不动**保留，
既不减少也不增加延迟。

**记录回显**：`ControlStep.feedback_step_index` 把分配器自带的 `step_index` 抄进记录，
使"第 k 个周期消费了第 k−1 个分配结果"在日志里**显式可见**。

**测试**：`test_feedback__*`（5 项，含"失败步不得被修复"）。

---

## 3. 实现中确认的**两条延迟**（端到端恒等式）

在编写集成测试时，用**闭式恒等式**（而非宽松界）钉住了时序，实测确认：

```
cycle 0        : 门控关闭（尚无分配结果可报，RC-AW3）⇒ ξ = 0
cycle ≥ 1      : 门控开启（分配为 exact）⇒ ξ 每周期累加 dt·e_ω
输出恒等式     : τ(k) = I · (kp·e_ω(k) + ki·ξ_reported(k−1))
```

即两条独立延迟**同时**可见：

1. **分配报告晚一个周期**（AC-22）：因此第 0 个周期积分不动；
2. **控制律用的是"本步之前"的积分，而 `status()` 报告的是"本步之后"的**
   （Phase 3B-3b-1 的 **CL-6** 顺序）：因此本步累加的增量要到**下一步**才出现在 τ 里。

**测试**把该闭式逐周期断言（40 个周期，`rel=1e-9`），并额外断言：
门控仅在 cycle 0 关闭、积分每开环周期恰好增加 `dt·e_ω`、且始终不超过 `integral_limit_body_rad`。
**任何** 少一步、多一步、重复一步的编排都会立刻破坏该式。

> **一处值得记录的写法陷阱**：惯量乘的是**整个角加速度命令**，所以积分项是
> `I·ki·ξ`，**不是** `I·kp·ki·ξ`。我第一版测试把它写成 `I·kp·(e_ω + ki·ξ)`，
> 与实现相差一个 `kp` 因子——**这正是本恒等式存在的意义**：它把"公式抄错括号"
> 这种错误从"数值看起来差不多"变成"立刻失败"。

---

## 4. 与冻结约束的逐条一致性

| 约束 | 本阶段如何遵守 |
|---|---|
| **D-033** `controller → wrench → mixer` | 编排层输出 `Wrench` 即止；**不调用** mixer，前馈/补偿全在 controller 侧 |
| **D-034** `AllocationFeedback` | 六字段对象**原样**路由到速率环；不缓存、不改写、不分支 |
| **D-038** 注入、不读配置 | 两条环**构造好后注入**；本层不读文件、不依赖 `ParamLoader`、**不 import `core.dynamics`** |
| **D-041** `AttitudeCommand` | 对象同一性传递；本层不重构、不增删字段 |
| 不改 `core` / `mixer` | 仅**读取** `QuadState` 与 `Wrench` 类型；`git diff` 为空 |
| 不实现 altitude/position | 声明式测试断言**可执行代码**中不出现 outer-loop 名称 |
| 不新增控制算法 | 结构式测试断言无 `np.cross/sin/cos/clip/linalg`、无增益名 |

> **分层归属（A1/A2）**：编排一条**只向下**调用的序列，属 L3（控制层），
> 因此放在 `controllers/`，**不是** `simulation/`。放进 `simulation/` 会把
> "谁调用谁"倒置，并使 `simulation` 反过来依赖 `controllers` 的细节。
> 测试 `test_source__the_pipeline_lives_in_the_control_layer` 固定这一点。

---

## 5. 开放项（本阶段新增）

| ID | 事项 | 现状 / 建议 | 影响 |
|---|---|---|---|
| **P3B3B3-O-1** | 是否提供"由 `QuadParams` 一键装配"的便利构造？ | 现状：**不提供**，两环必须显式注入。理由：速率环需要惯量张量，而**惯量的组合点**是 `P3B1-O-1` 的未决问题；在本层组合等于**顺手回答**它，并引入 `core.dynamics` 依赖（违反 A4） | 若需要，建议先在 `P3B1-O-1` 定案 |
| **P3B3B3-O-2** | `dt` 校验容差（1e-9 相对）是否合适？ | 现状：与浮点往返量级一致；文档化为"比较容差"而非设计常量 | 过紧会误拒合法的 `1/control_rate_hz` 往返 |
| **P3B3B3-O-3** | 是否要求编排层持有 `control_rate_hz → dt` 的派生？ | 现状：**不持有**；由调用方给出并校验（PB-3）。派生点仍在**入口**（D-035） | 若将来需要自校验派生，须避免形成第二个时间来源 |
| **P3B3B3-O-4** | 是否需要"零阶保持"辅助（一个控制周期内重复下发同一 `Wrench`）？ | 现状：不需要——本层不推进物理子步，`dt` 已是控制周期 | 属 Phase 6 主循环 |
| **P3B3B3-O-5** | `ControlStep` 是否要携带 `AllocationFeedback` 全量（而非仅 `step_index`）？ | 现状：只回显 `step_index` 与两环饱和标志。实验层已由 D-028 要求记录四字段（其自身持有所需对象） | 影响日志耦合度 |
| **R3B-O-9…O-11** | `omega_body_radps` 保留（O-9 已关闭）、`AttitudeReference` 回写（O-11 未决）、`epsilon_alpha` 归属（O-6 未决） | 见 `phase3b3b1_decisions.md` / `phase3b3b2_decisions.md` | —— |

---

## 6. 下一步（**不属本阶段**）

编排边界已建立，两条环可以按冻结顺序被驱动。尚未做、且**本阶段明确不做**的：

1. **位置/高度环**（Phase 4，`controllers/position`）——加入后它将向本边界提供
   `total_thrust_N` 与 `AttitudeReference`（当前由调用方直接给出）；
2. **闭环仿真**（Phase 6）：把 `state` 从积分器接过来、把 `Wrench` 交给 `allocate`、
   把 `AllocationFeedback` 接回下一周期——本边界已为其留好全部接口，
   但**主循环与积分器不在本阶段**；
3. **S-37 端到端验证**：实验层的四字段记录（`timestamp` / `requested_wrench` /
   `raw allocation` / `failure_reason`）需要主循环才能完整落地。

> **本阶段在此停止。** 编排边界（顺序 / 生命周期 / `dt` / 状态读取 / 命令连接 /
> 反馈回流）已冻结并测试通过；未进入 Phase 4，未做闭环仿真。
