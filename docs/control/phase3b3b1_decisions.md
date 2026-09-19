# Phase 3B-3b-1 决策记录：RateController 实现

> **状态: FROZEN (Phase 3B-3b-1 交付即实现澄清)**
> 文档版本: `0.1.0` ｜ 阶段: **Phase 3B-3b-1 — Rate controller implementation**
> 基线: `HEAD = b8e6142`（Phase 3B-3b-0 调研）+ D-033…D-051
> 上游依据: [`rate_controller_design.md`](rate_controller_design.md)（Phase 3B-1，FROZEN，公式 RC-*）·
> [`phase3b3a_decisions.md`](phase3b3a_decisions.md)（D-045…D-051，参数体系）·
> [`../reference_projects/controller_implementation_reference.md`](../reference_projects/controller_implementation_reference.md)（§6.1 实现建议）
>
> **交付物**：`controllers/` 包（5 个 `.py`）+ `tests/unit/test_rate_controller.py`。
> **未实现**姿态环（属 3B-3b-2）；`core/**`、`configs/**`、`simulation/**`、`experiments/**` 零改动。

---

## 1. 本阶段交付

| 文件 | 内容 |
|---|---|
| `controllers/__init__.py` | 包说明：控制器**输入契约**归此处，物理内核归 `core/` |
| `controllers/reference.py` | `AllocationFeedback`（D-034 六字段 + `from_result`）· `AttitudeCommand`（D-041） |
| `controllers/rate/config.py` | `epsilon_alpha`（唯一的实现层数值常量，含归属论证） |
| `controllers/rate/controller.py` | `RateController` · `RateControlStatus` · `SaturationFlag` · `FeedforwardFlag` |
| `controllers/rate/__init__.py` | 包导出 |
| `tests/unit/test_rate_controller.py` | 43 项测试（`R1-V-01…R1-V-13` 的可执行形式） |
| `pyproject.toml` | `mypy.files` 加入 `controllers`（+1 行注释说明理由） |

**测试计数**：377 → **420 passed**（+43）。`ruff` 与 `mypy`（34 files）均干净。

---

## 2. 实现澄清（编号续 CL-5，本阶段新增）

> 与 CL-1…CL-5 同性质的记录：实现过程中遇到**规范未完全指定**之处，
> 每一处都**显式记录**在此并进入测试，**没有静默偏离**。

### CL-6 — 积分状态的**时序**（RC-U4' 用 ξ(k)，RC-I3 产出 ξ(k+1)）

**问题**：设计文档的两条公式分别写作

```
[RC-U4']   u_cmd = Kp·e_ω + Ki·ξ − Kd·ω̇
[RC-I3]    ξ(k+1) = Π_ξ( ξ(k) + dt·e_ω(k)·g(k) )
```

二者都写明**当前**积分用 `ξ(k)`、更新产出 `ξ(k+1)`，但"同一函数内先算哪个"在文档层面
并未被一句话钉死（文档只钉死了**公式的索引语义**）。

**实现中真实发现的缺陷**：第一版实现先更新 `ξ`、再用更新后的值算 `u_cmd`，
即让控制律使用了"属于下一刻"的状态。这不是风格问题：它是一个**一步超前**，
R1-V-07（`dt·e_ω` 增量恒等式）立即暴露了它（残差 `dt·e_ω·Ki`）。

**冻结算法的顺序**：

```
1. 计算 e_ω（RC-E1）
2. 计算 ω̇^(meas)（RC-U9）
3. 读取门控 g（RC-AW2）
4. 用 ξ(k) 计算 u_cmd 并限幅（RC-U4' / RC-U13）        ← 用的是"旧" ξ
5. 计算 ξ(k+1) = Π_ξ(ξ(k) + dt·e_ω·g) 并**保存供下一步**（RC-I3）  ← 产出"新" ξ
6. 叠加前馈、乘 I、加陀螺项、力矩限幅（RC-U5/U6/U7）
```

**依据**：RC-U4' 与 RC-I3 的**索引本身**已蕴含该顺序；CL-6 只是把它写成可执行契约。
**测试**：`test_dt__derivative_term_is_the_differenced_measured_rate` 同时断言
"本步输出 = 用 ξ(k) 算出的值" 与 "本步结束后 ξ(k+1) = dt·e_ω"，两半合起来才能锁住顺序。

### CL-7 — `u_max` 限的是 **PID 输出**，不是总命令

**问题**：RC-U13 写作 `u_cmd_i = sat(kp_i e_i + ki_i ξ_i − kd_i ω̇_i, ±u_max_i)`，
而 RC-U6 写作 `u = u_cmd + u_ff`。于是"`u_max` 是否也约束前馈"需要明确。

**冻结解读**：`u_max` **只约束 `u_cmd`**（RC-U13 的 `sat` 作用对象就是 `u_cmd`），
前馈在限幅**之后**加入（RC-U15 的顺序：先合成 `u_cmd` → 限幅 → 加前馈 → 乘 `I`）。
故**总命令角加速度可以合法超过 `u_max`**。

**依据**：RC-U13 的 `sat(...)` 括号内**只有** PID 三项；RC-U15 把"限幅"排在
"乘 `I` 并加陀螺前馈"之前，但前馈 `u_ff` 属 RC-U6、不在 `sat` 的参数里。
**测试**：`test_limit__output_limit_bounds_the_pid_term_not_the_feedforward`。

### CL-8 — `epsilon_alpha` 落为实现层常量（关闭 `P3B1-O-7`）

**裁决建议的落地**：`P3B1-O-7` 的两个选项（参数文件键 vs 实现层常量），
设计文档倾向选项 2（与 CL-3 的 `ALLOCATION_TOLERANCE_RADPS2` 同类）。
本阶段**按该倾向实现**：`controllers/rate/config.py` 中集中定义 `epsilon_alpha = 1e-9`，
并在 docstring 里写明为什么需要容差（否则 `alpha >= 1.0` 的浮点比较会几乎每步都冻结积分）。

> **待确认**：这是"按文档倾向实现"而非"裁决已下达"。若负责人改为参数化，
> 则 `control.rate` 需新增键 ⇒ **须走 ADR**（D-049 冻结键集），
> 且本常量改为注入值。已记为 `R3B-O-6`（§5）。

### CL-9 — `AllocationFeedback.alpha` 在失败时的取值

**问题**：`AllocationFailure` **没有** `alpha` 字段（AS-4 明文：失败对象故意不含转子命令，
也不含缩放因子）。但 `AllocationFeedback` 的六字段是**必含**集合（D-034），
于是失败时 `alpha` 必须有个值。

**冻结取值**：失败时 `alpha = 1.0`，并在文档与 docstring 中写明
**该字段在失败时无语义**——判定成功只允许用 `allocation_ok`，**禁止**用 `alpha`。
**理由**：`1.0` 是中性值，不会让一个只看 `alpha` 的粗糙实现误判为"部分兑现"；
而把 `alpha` 设为 `0.0` 会让"完全未兑现"与"缩放到零"混淆。
**测试**：`test_recording__status_exposes_the_allocation_report` 断言
`allocation_ok=False` 时 `alpha == 1.0` **且**门控为 0。

### CL-10 — 基线在 `omega_min = 0` 下**无法产生** `scaled` 分配结果（记录，不修补）

**发现**（实现期间由测试搜索发现，**如实记录**）：
在冻结基线的对称 X 几何 + `omega_min = 0` 下，SA-3 的 `status="scaled"` 分支
**不可达**：可行域 `[0, ω_max²]⁴` 是过原点的锥，任何**分量全正**的请求本来就在锥内
（返回 `exact`），而把力矩加大到越界时**必有一个分量先变负**（返回
`NEGATIVE_COMPONENT`）。`scaled` 需要"全正 **且** 某分量高于上界"，该几何不产生这种组合。

**处置**：**不**为了让测试"跑通"而构造人为参数。改为两条测试：
1. `test_integration__baseline_allocator_cannot_produce_a_scaled_outcome`
   —— 把该发现变成**断言**（搜索整个可用力矩范围仍为 `None`）；
2. `test_gate__a_scaled_feedback_freezes_and_is_recorded`
   —— 直接构造 `alpha < 1` 的 `AllocationFeedback` 来验证**控制器侧**的门控分支
   （控制器拥有的是门控逻辑，不是分配器的可行性）。
   同时保留 `AllocationFeedback.from_result` 在**真实** `exact` / `Failure` 结果上的测试。

> **为什么这很重要**：`alpha < 1` 的代码路径**不能**由仓库基线触发。
> 任何"闭环仿真里自然会出现缩放"的假设都是错的；要测试它必须**显式构造**。

---

## 3. 与冻结数学的逐条对照

| 公式 | 位置 | 测试 |
|---|---|---|
| RC-E1 `e_ω = ω_ref − ω` | `controller.update` | `test_identity__…`（R1-V-02 的期望值重算） |
| RC-U4' PID（**参考角加速度形式**） | 同上 | 同上 + `test_output__is_a_wrench_with_physical_units` |
| RC-U5/U6 前馈叠加 | 同上 | `test_feedforward__alpha_reference_is_added_and_absent_means_zero` |
| RC-U7 `τ = I·u + ω×(Iω)` | 同上 | **R1-V-02**（代入 D-12 复原 `u`）+ **R1-V-03** |
| RC-U9 差分实测角加速度、首步为零 | 同上 | `test_dt__derivative_term_is_the_differenced_measured_rate` |
| RC-U13 + **CL-7** 限幅对象与顺序 | 同上 | `test_limit__output_limit_bounds_the_pid_term_not_the_feedforward` |
| RC-AW1/AW2 门控 | `_accumulation_gate` | `test_gate__*`（4 项） |
| RC-AW3 `feedback is None` ⇒ 冻结 | 同上 | `test_gate__first_step_without_feedback__freezes_the_integral` |
| RC-AW4 冻结不清零 | `update` | `test_gate__unconfirmed_failed_or_scaled__freezes_exactly`（逐分量**位相等**） |
| RC-AW6 禁固定限幅代替门控 | 门控独立于投影 | `test_freeze__no_second_overshoot_when_accumulation_resumes` |
| RC-AW8 前馈不受门控 | `update` | `test_gate__a_scaled_feedback_…`（前馈仍生效） |
| RC-I3 投影 + **CL-6** 时序 | `update` / `_project_integral` | `test_limit__integral_projection_reports_itself` + D-term 测试 |
| RC-I5 仅显式复位 | `reset_integral` | `test_reset__is_explicit_and_never_automatic` |
| RC-I6 整向量门控 | 标量 `g` | `test_gate__failure_does_not_split_the_axes` |
| RC-I7 `ξ_max` 是数值保护 | 投影 + 标志 | `test_limit__integral_projection_reports_itself` |
| RC-I9 输出限幅不门控积分 | 顺序 | `test_limit__output_limiting_does_not_gate_the_integral` |
| RC-FF2 开关可观测 | `status()` | `test_feedforward__switches_are_reported` |
| RC-FF2b 开关独立 | `update` | `test_feedforward__gyro_ff_off_removes_only_the_cross_term` |
| **D-038** 注入、不读文件 | 全模块 | `test_source__does_not_read_files_or_import_the_loader`（AST 扫描） |

---

## 4. 实现期间发现的**真实缺陷**（已修，记录在案）

| # | 缺陷 | 发现方式 | 处置 |
|---|---|---|---|
| 1 | **积分时序**：先更新 `ξ` 再用——控制律读到"下一刻"的状态 | R1-V-07 的 `dt·e_ω` 增量断言残差 = `dt·e_ω·Ki` | **CL-6**：改为"用 ξ(k) 算输出，再产出 ξ(k+1)"；测试同时锁住两半 |
| 2 | **`status()` 里有一处草稿残留**（重复构造 `enabled` 列表，含占位赋值） | 自查（写完后逐行复核） | 重写为显式的 `FeedforwardFlag`，并把"前馈开关"与"饱和标志"分成两个枚举——混在一处会让"无标志"歧义 |

> 两条都不是"测试凑合过去"：第 1 条是**契约级**错误（会在闭环里表现为一步相位超前），
> 第 2 条是**可观测性**错误（状态查询会报错值）。

---

## 5. 开放项（本阶段新增，需负责人裁决）

| ID | 事项 | 现状 / 建议 | 影响 |
|---|---|---|---|
| **R3B-O-6** | `epsilon_alpha` 的最终归属（`P3B1-O-7` 的收口） | 本阶段按设计文档倾向实现为**实现层常量**（CL-8）；若改为 `control.rate` 参数键，**须走 ADR**（D-049） | 参数键集合；若参数化则 `control.rate` 由 14 键变 15 键 |
| **R3B-O-7** | `AllocationFeedback` 在失败时 `alpha` 的取值是否应写入 `phase3_decisions.md`/`phase3b1_decisions.md` 的字段表？ | 建议写入（CL-9 目前只在实现与本文件记录） | 文档一致性；不改代码 |
| **R3B-O-8** | CL-10 的发现是否要提升为一条**验证条目**（"基线不可达 `scaled`"）？ | 建议登记（它是一条关于**参数集**的事实，不只关于控制器） | `validation_plan.md` 编号（`P3A-O-5`/`P3B1-O-8` 同类） |
| **P3B1-O-3** | D 项输入形式（`ω̇^(meas)` vs `α_ref − ω̇^(meas)`） | **本阶段已按 v1 冻结选择实现**（`ω̇^(meas)`，RC-U11）；替代形式仍未评估 | 若将来切换须走 ADR |
| **P3B1-O-2** | 逐轴条件积分 | **本阶段按 v1 冻结选择实现**（整向量门控，RC-I6） | 同上 |
| **P3B2-O-3 / R3B-O-2** | 二阶参考模型 | 仍未引入（姿态环属 3B-3b-2） | 姿态环设计 |

---

## 6. 下一步（**不属本阶段**）

**Phase 3B-3b-2（AttitudeController 实现）** 的入口条件：

1. 实现 `controllers/attitude/`：注入 `AttitudeControlParams`，在**注入时**把
   `max_tilt_rad` 换算为 `e_sin_max = 2·sin(θ/2)`（**派生量不落盘、不持久化**，D-043/AT-C4a）；
2. 输出 **只有** `AttitudeCommand{omega_ref_body_radps, alpha_ref_body_radps2}`
   （D-041/D-042）；**不接收** `AllocationFeedback`（D-036 ⇒ 无累积可冻结，AT-36）；
   **不读** `ω_b` 用于反馈（AT-21 禁 D 项），仅用于 AT-5 注的代数依赖；
3. **无内部状态**（AT-6）、**无参考模型**（除负责人另裁 `P3B2-O-3`）；
4. P0 测试：**R2-V-11**（`ω_ref` 语义恒等，跨环）、**R2-V-02**（含偏航的符号自检）、
   **R2-V-07/R2-V-08**（无积分、不消费反馈）；
5. 跨环：本阶段的 `RateController` 已可作为对端消费 `AttitudeCommand`（`update(command=…)`），
   `R2-V-11` 因此可以写成真正的**跨环恒等测试**。

> **本阶段在此停止。** RateController 已实现并通过全部验证；姿态环未开始。
