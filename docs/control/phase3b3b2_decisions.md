# Phase 3B-3b-2 决策记录：AttitudeController 实现

> **状态: FROZEN (Phase 3B-3b-2 交付即实现澄清；同步任务已完成)**
> 文档版本: `0.2.0` ｜ 阶段: **Phase 3B-3b-2 — Attitude controller implementation**
> 基线: `HEAD = ee52839`（Phase 3B-3b-2）+ D-033…D-051
> 上游依据: [`attitude_controller_design.md`](attitude_controller_design.md)（Phase 3B-2，FROZEN，AT-*）·
> [`rate_controller_design.md`](rate_controller_design.md)（Phase 3B-1）·
> [`phase3b3b1_decisions.md`](phase3b3b1_decisions.md)（CL-6…CL-10，速率环实现）·
> [`../reference_projects/controller_implementation_reference.md`](../reference_projects/controller_implementation_reference.md)（§6.2）
>
> **交付物**：`controllers/attitude/`（2 个 `.py`）+ `controllers/reference.py` 新增
> `AttitudeReference` + `tests/unit/test_attitude_controller.py`（59 项）。
> **未实现**位置/高度环；`core/**`、`configs/**`、`mixer`、`simulation/**`、`experiments/**` 零改动。
>
> **📌 同步任务（本轮，`R3B-O-9` / `R3B-O-10` closed）**
> 1. **AT-10 更正落地**：`attitude_controller_design.md` 升至 `1.2.0`，
>    **删除**错误的"矩阵等价式"，加入 **CORRECTION NOTICE**，
>    冻结定义 `e_att = 2·q_e,vec` **保持不变** ⇒ **`R3B-O-10` 关闭**。
> 2. **CL-12 定案**：`omega_body_radps` **保留为接口输入**（签名不变）、
>    当前 P-only 律**不消费**；**不修改接口、不走 ADR** ⇒ **`R3B-O-9` 关闭**（见 §2.1）。
> 3. **占位文件清理**：删除 `controllers/rate/.gitkeep`、`controllers/attitude/.gitkeep`；
>    保留 `controllers/position/.gitkeep`。
> 4. **未改动**任何控制器实现逻辑、`core/**`、`configs/**`。

---

## 1. 本阶段交付

| 文件 | 内容 |
|---|---|
| `controllers/attitude/controller.py` | `AttitudeController` · `AttitudeControlStatus` · `AttitudeSaturationFlag` · 四元数原语（`quaternion_conjugate` / `quaternion_multiply` / `shortest_path_quaternion` / `attitude_error_body_rad`） |
| `controllers/attitude/__init__.py` | 包导出 |
| `controllers/reference.py` | **新增 `AttitudeReference`**（AT-I4 的输入对象：`q_ref_wb` + 两个可选前馈） |
| `tests/unit/test_attitude_controller.py` | 59 项（`R2-V-01…R2-V-13` 的可执行形式） |

**测试计数**：420 → **479 passed**（+59）。`ruff` 与 `mypy`（37 files）均干净。

### 1.1 为什么新增 `AttitudeReference`（而不是复用 `AttitudeCommand`）

Phase 3A/3B 的设计里有两个**同名不同向**的对象：

| 对象 | 方向 | 内容 |
|---|---|---|
| `AttitudeCommand`（AT-I1 / D-041） | 姿态环 **→** 速率环 | `omega_ref_body_radps` + `alpha_ref_body_radps2` |
| `AttitudeReference`（AT-I4） | 外环 **→** 姿态环 | **`q_ref_wb`** + `omega_ref_ff_body_radps` + `alpha_ref_body_radps2` |

**关键差别**：**四元数只属于输入**。姿态环**不返回姿态**，它返回一个**速率参考**（AT-C3）。
把 `q_ref_wb` 塞进 `AttitudeCommand` 会暗示"姿态环的产物包含姿态"，
从而使"谁产生姿态、谁消费姿态"在类型层面变得含混。因此本阶段**新增** `AttitudeReference`，
并按 Phase 3A §3.4 的草案字段命名（`omega_ref_ff_body_radps`），
以免与输出对象的 `omega_ref_body_radps` 混淆。

> 这是**新增类型**而非新增参数键，故不触及 D-049 的键集冻结。

---

## 2. 实现澄清（编号续 CL-6…CL-10）

### CL-11 — 姿态误差是 **`sin(θ/2)` 度量**，不是 `sin(θ)` 度量（**本阶段最重要的澄清**）

**发现的冲突**：设计文档 AT-10 把等价形式写作

```
e_att = 2·(q_e,w·I₃ + [q_e,vec]×)·q_e,vec
```

但该表达式**并不等价**于冻结的 `e_att = 2·vec(q_e)`（AT-E3）：

```
[q_e,vec]× · q_e,vec ≡ 0
⇒ 2·(w·I₃ + [v]×)·v = 2·w·v
```

即它退化为 **`2·w·v`**，其范数为 **`sin θ`**；而冻结形式 `2·v` 的范数是 **`2·sin(θ/2)`**（AT-E4/AT-8）。

**数值对照（本阶段实测）**：

| `θ` | `2·|v|`（冻结形式） | `2·w·|v|`（文档字面式） | 是否相等 |
|---|---|---|---|
| `1e-6` | `1.0000000e-6` | `1.0000000e-6` | ✅（一阶相同） |
| `0.1` | `0.0999583` | `0.0998334` | ❌ |
| `1.0` | `0.9588511` | `0.8414710` | ❌ |
| `2.0` | `1.6829420` | `0.9092974` | ❌ |
| `π` | **`2.0000000`** | **`0.0000000`** | ❌ |

**裁决性判据**：`2·w·v` 在 **180° 时归零**——一架**完全倒飞**的四旋翼会被报告为
"姿态误差为零"，而 `sin(θ/2)` 形式在 180° 处达到其**最大值 2**（AT-8）。
此外 §6.4 的倾角限幅把 `‖e_att,xy‖` 与 `2·sin(θ_max/2)` 直接比较（AT-C4a），
**该比较只在 `sin(θ/2)` 空间中才有意义**。

**冻结论断**：**实现采用 `e_att = 2·vec(q_e)`**（与 AT-E3/AT-C4a 自洽）。
AT-10 中那句"矩阵形式等价"的括号说明是**设计文档的笔误**（`[q_e,vec]×·q_e,vec = 0`），
**不构成第二种合法约定**。AT-E1/AT-E3 的公式本身无歧义，故本澄清**不改动任何冻结量**，
只把文档中一句错误的等价性说明标注为笔误。

**测试**：
* `test_error__is_the_sine_half_measure_not_the_sine_measure`
  —— 用 **90°**（`√2` vs 文档式的 `1`）与 **180°**（`2` vs `0`）**钉住约定**；
* `test_error__agrees_with_the_rotation_vector_constructed_from_the_angle`
  —— 用 `θ = 2·atan2(|v|, w)` 独立重构，**不经过四元数乘法**，交叉验证 Hamilton 符号；
* `test_error__small_angle_limit_is_linear_in_the_angle` —— 记录"两种约定在一阶上相同"，
  这解释了为什么该笔误在文档评审时不易被发现。

### CL-12 — `omega_body_radps` 是**签名要求**，但控制律不消费它

**问题**：AT-5 的说明指出速率前馈通道在代数上依赖 `ė_att = ω_ref − ω_b`（AT-N2），
据此把 `ω_b` 列为姿态环的输入（AT-5 表格、AT-I3 签名）。但本环的**控制律**
（AT-C1/AT-C4）是**纯比例 + 前馈**，其输入是**误差**与**参考前馈**，
`ω_b` 并不出现在任何一条公式里；AT-21 又明确**禁止**用 `ω_b` 做阻尼（那才是 D 项）。

**实现处置**：
1. `omega_body_radps` **保留为必需关键字参数**（遵守冻结签名 AT-I3，不擅自改接口）；
2. **校验**它（形状 3、有限），使调用方传错时立即失败；
3. **不消费**它，并以注释说明理由，避免读者以为"忘了用"；
4. **测试钉死**：`test_scope__the_loop_does_not_use_the_measured_rate_for_feedback`
   —— 固定姿态与参考、令 `ω_b` 取 `0 / 1 / 100 rad/s`，输出必须**逐分量相同**。

> **为什么这样做而不是删掉参数**：删参数是**接口变更**，属 D-041/AT-I3 的修订范围。
> **同步任务定案（`R3B-O-9` closed）**：负责人裁决 **保留接口、不消费、不走 ADR**。
> 因此本实现的选择被确认为**最终决定**而非临时状态：
> `omega_body_radps` **保留并校验**，当前 P-only 律**不消费**它；
> `attitude_controller_design.md` 的 AT-5 已加入 **CLARIFICATION CL-12**，
> 把"签名要求"与"当前律不消费"这两件事分别写明，避免读者误以为实现漏了功能。
>
> **不得静默漂移的约束**：实现必须持续持有
> `test_scope__the_loop_does_not_use_the_measured_rate_for_feedback`
> （令 `ω_b` 取 `0 / 1 / 100 rad/s`，输出逐分量相同）；
> 若将来因引入参考模型或 D 项而需要消费 `ω_b`，属**控制律变更**，须走 ADR 并同步修订 AT-21/AT-C1。

### CL-13 — 前馈在**限幅之后**加入（与速率环 CL-7 同构）

AT-C4 的 `sat` 只作用于 `ω_p = Kp_att ⊙ e_att`（AT-C1/C2），AT-C3 再把
`ω_ref_ff_body` 加上去。因此**总速率命令可以合法超过 `max_yaw_rate_radps`**。
与速率环 `u_max` 的处置一致（CL-7）：限幅是"本环自身命令"的性质，
**不得吞掉外环给出的轨迹前馈**。
**测试**：`test_limit__feedforward_is_added_after_limiting`。

### CL-14 — 防御性重归一化必须**可观测**

AC-4/AC-6 允许控制器在入口做一次防御性重归一化，而状态层每步已归一化，
故"轻微偏离单位模长"是已知数值现象而非错误。实现采取：

* `|‖q‖ − 1| ≤ 1e-9` ⇒ 静默归一化（正常数值漂移）；
* 超出该容差 ⇒ 归一化**并置 `quaternion_renormalised` 标志**（状态查询可见）；
* `‖q‖ = 0` ⇒ **拒绝**（`C-13`：零模长无法恢复姿态）。

**测试**：`test_injection__a_small_radial_drift_is_tolerated_silently`、
`test_injection__a_materially_non_unit_quaternion_is_reported`、
`test_injection__a_degenerate_quaternion_is_rejected`，
以及 `test_injection__renormalisation_does_not_change_the_attitude_semantics`
（缩放四元数不得改变命令）。

### CL-15 — `max_tilt_rad` 在本平台的含义：**姿态误差**的倾角上限

Phase 3B-2 的 `max_tilt_rad`（D-043/D-049）限的是**姿态误差的倾角分量**
（`e_att` 的 `x_b`/`y_b` 部分），不是"机体系相对世界的倾角"。
两者在**参考水平**时数值相同，但**参考本身倾斜**时并不相同。
本实现按前者（AT-C4 的定义）实现，并在代码与文档中一律称 **tilt error bound**，
避免与 Phase 4 位置环的"倾角限制"（A-04 `limitTilt`，约束的是**推力矢量方向**）混淆。

---

## 3. 与冻结条款的逐条对照

| 条款 | 落实位置 | 测试 |
|---|---|---|
| **D-041** 输出 `AttitudeCommand{ω_ref, α_ref}` | `update` 返回值 | `test_output__is_an_attitude_command_with_both_fields` |
| **D-042** 输出对象**不含已删除的 `w_ff`**，也不含任何 `Wrench` 字段 | `AttitudeCommand` 定义（该旧字段已于 D-042 删除） | `test_output__carries_no_wrench_field` |
| **D-036** 无积分、无积分状态 | 无累积成员 | `test_scope__the_loop_has_no_integral_state` |
| **D-036** 不消费 `AllocationFeedback` | 签名无该参数；模块**不 import** `core.mixer` | `test_scope__the_loop_does_not_accept_allocation_feedback`、`test_scope__allocation_feedback_is_not_imported_by_the_attitude_module` |
| **D-038** 注入、不读 YAML、不依赖 `ParamLoader`、不 import `core.dynamics` | 构造签名 + AST 扫描 | `test_source__does_not_read_files_or_import_the_loader`、`test_injection__*` |
| **AT-E1/AT-E3** 误差定义 | `attitude_error_body_rad` | `R2-V-01` 三项 |
| **AT-S1…AT-S4** 最短路径 + 顺序 | 同上 + `shortest_path_quaternion` | `R2-V-03` 四项 |
| **AT-E4/AT-8** 小角极限与上界 | 同上 | `test_error__small_angle_limit…`、`test_error__magnitude_is_bounded_by_two` |
| **AT-C1/AT-C3** 控制律与前馈 | `update` | `test_control_law__*`、`test_feedforward__*` |
| **AT-C4/AT-C4a/b/c** 分离限幅 | `update` | `test_limit__*`（7 项） |
| **AT-18** 三条符号自检 | —— | `test_sign__*`（含**偏航**） |
| **AT-21** 无 D 项 | 不消费 `ω_b` | `test_scope__the_loop_does_not_use_the_measured_rate_for_feedback` |
| **AT-24** 缺失前馈为显式零 | `update` | `test_feedforward__absent_acceleration_returns_an_explicit_zero` 等 3 项 |
| **AT-36** 不参与 anti-windup | 见 D-036 行 | 同上 |
| **AT-39** 派生量不落盘 | 构造期换算 `e_sin_max` | `test_limit__derived_tilt_bound_matches_two_sine_half` |
| **R2-V-11** 跨环恒等 | 与 `RateController` 串联 | `test_cross_loop__*`（4 项） |

---

## 4. 本阶段发现的**真实问题**（记录在案）

| # | 问题 | 性质 | 处置 |
|---|---|---|---|
| 1 | 设计文档 AT-10 的"矩阵等价形式"**不等价**（退化为 `2wv`，180° 归零） | **文档笔误**（`[v]×v ≡ 0`），实现无缺陷 | **CL-11**：实现坚持 AT-E3；用 90°/180° 两点钉住约定；记录笔误 |
| 2 | `ω_b` 在冻结签名中必需、但控制律不消费 | **接口与实现的语义差** | **CL-12**：保留校验、不消费、测试钉死"变化 `ω_b` 不改变输出"，登记 `R3B-O-9` |
| 3 | 我的首版测试把"矩阵形式"当作等价式去断言 | **测试缺陷**（会掩盖 CL-11） | 改为断言**真正的**不变量（sin(θ/2) 约定、旋转矢量重构、小角极限） |

> 第 1 条值得强调：如果当初"按文档字面"实现矩阵形式，**悬停、小角、稳态测试全部会通过**，
> 而在接近 180° 的姿态误差下控制器会**输出零命令**——这是本阶段最有价值的发现。

---

## 5. 开放项（本阶段新增）

| ID | 事项 | 状态 / 建议 | 影响 |
|---|---|---|---|
| **R3B-O-9** | `omega_body_radps` 是否应保留在 `AttitudeController.update` 签名中？ | ✅ **已裁决（同步任务）**：**保留为接口输入**（签名不变）、当前 P-only 律**不消费**、**不修改接口、不走 ADR**。设计文档 AT-5 已加入 CLARIFICATION CL-12。实现须持续持有"变化 `ω_b` 不改变输出"的断言 | — |
| **R3B-O-10** | AT-10 的矩阵等价式是否要在**设计文档**中就地更正？ | ✅ **已裁决并落地（同步任务）**：`attitude_controller_design.md` `1.1.0 → 1.2.0`，**删除**错误等价式、加入 **CORRECTION NOTICE**；冻结定义 `e_att = 2·q_e,vec` **保持不变** | — |
| **R3B-O-11** | `AttitudeReference` 的命名与字段是否需回写 Phase 3A §3.4 的草案？ | ⏳ 建议回写（草案里就叫 `omega_ref_ff_body_radps`，实现已按此命名） | 文档一致性 |
| **R3B-O-6…O-8** | `epsilon_alpha` 归属、CL-9 字段表、CL-10 验证条目 | ⏳ 仍未裁决（见 `phase3b3b1_decisions.md` §5） | —— |
| **P3B2-O-3 / R3B-O-2** | 二阶参考模型 | ⏳ 仍未引入（本环按纯 P + 前馈实现，AT-C1）。**注意**：引入它会要求消费 `ω_b`，从而触发 `R3B-O-9` 的"须走 ADR"条件 | 阶跃整形 |
| **P3B2-O-4** | 是否需"独立关闭姿态环"的开关 | ⏳ 现状：用增益表达；`enable_rate_ff=false` 会连带关闭 P 通路（AT-25，已记录） | 键集合（须 ADR） |
| **P3B1-O-8 / P3B2-O-7** | `R1-V-*` / `R2-V-*` 的正式编号 | ⏳ 条目**已全部实现**（43 + 59 项），编号仍未登记 | 覆盖缺口追踪 |

---

## 6. 下一步（**不属本阶段**）

两条环现已**同时存在且接口对接**（`AttitudeController.update` 的输出可直接作为
`RateController.update(command=…)` 的输入，测试已覆盖）。尚未做的是：

1. **闭环仿真**：`simulation/integrator` 与主循环（Phase 6）——**本阶段不做**；
2. **位置/高度环**（Phase 4，`controllers/position`）——**本阶段不做**；
3. 若负责人要求，可做 **S-37 的端到端验证**：用真实 `allocate` 结果驱动
   `AllocationFeedback`，在闭环前先证明"失败步不累积、输出不变"（当前已在速率环
   单测中覆盖 D-028 的语义，但尚无跨环 + 分配器的完整链路测试）。

> **本阶段在此停止。** RateController 与 AttitudeController 均已实现并通过全部验证；
> 位置/高度环未开始，闭环仿真未开始。
