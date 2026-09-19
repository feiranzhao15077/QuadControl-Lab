# Phase 4 接口设计：高度 / 位置外环（Interface Design）

> **状态: PROPOSED（待负责人裁决；**仅接口契约**，不含控制律数学，不含参数数值）**
> 文档版本: `1.0.0` ｜ 阶段: **Phase 4 — Interface design (pre-coding)**
> 前置: [`control_baseline_release.md`](control_baseline_release.md)（Phase 3B 基线，**已冻结**）
> 上游依据: [`attitude_control_interface.md`](attitude_control_interface.md)（AC-*，§3.2 AC-6④ 外环上游形式）·
> [`../architecture.md`](../architecture.md) §3（目录映射：`controllers/position` = 位置环 + **高度环**，CF-7）·
> §5.1（单步闭环数据流：position → attitude → rate → mixer）§8（路线图）§9（D-001…D-055）·
> [`../theory/state_definition.md`](../theory/state_definition.md)（SD-1）·
> [`../theory/rigid_body_dynamics.md`](../theory/rigid_body_dynamics.md)（D-19 推力方向）
>
> **本阶段范围（负责人已确认）**：
> ① **只做接口契约**——类型 / 签名 / 时序 / 错误语义 / 退化语义；
> ② **本次显式定义推力输出契约**（消解 RC-8 留下的实质缺口）；
> ③ **不设计外环控制律数学**（无增益、无推导、无饱和律形式）；
> ④ **不填参数数值**、**不改 `core/params/schema.py` 的空占位类**；
> ⑤ **不写任何代码**。
>
> **本阶段只新增本文件**，并在 `docs/architecture.md` 登记 **D-056** 与 §10.9 开放项。
> **未修改** controller / mixer / `AllocationFeedback` / `configs/**` / 任何 `*.py`。

---

## 0. 本阶段不做什么（边界声明）

| 不做 | 原因 |
|---|---|
| 外环控制律（PD / 级联 / 饱和律数学） | 负责人明确排除；属后续独立阶段 |
| 外环增益数值、带宽、限幅数值 | 属控制律设计；且新控制值默认分类为 CH（D-050） |
| 把 `AltitudeControlParams` / `PositionControlParams` 从空占位类改为类型化类 | 属 schema 变更（需 `schema_version` 提升 + ADR），本轮**只提出**键集**候选**（§11） |
| 修改 `max_thrust_N` 的现状 | D-049 已冻结 `control.limits` 最终形状；本轮只定义**语义**，不填值 |
| 任何积分器 / 场景 / 指标 | Phase 6 |
| 估计器 | Phase 5 |

> **接口设计 ≠ 控制设计**。本轮冻结的是"外环与内环、外环与混控之间交换什么信号、
> 谁拥有它、什么时候可见、非法时怎么办"；"这些信号应该是多少"留待下一阶段。

---

## 1. 外环在已冻结数据流中的位置

`docs/architecture.md` §5.1 的闭环数据流**已冻结**，外环的位置无需重新决定：

```
   p_ref, ψ_ref
       │
       ▼
 ┌──────────────┐  q_ref / AttitudeReference   ┌──────────────┐
 │ position 环   │─────────────────────────────▶│ attitude 环  │
 │  (最外环,     │                              │              │
 │   含高度环)   │  T_cmd (总推力)                └──────┬───────┘
 └──────┬───────┘                                     │ ω_ref
        │                                             ▼
        │                                    ┌──────────────────┐
        │                                    │   rate 环         │
        │                                    └────────┬─────────┘
        │                                             │ τ_cmd
        ▼                                             ▼
 ┌─────────────────────────────────────────────────────────────┐
 │  core/mixer : 控制分配   (T_cmd, τ_cmd, geometry, kT, kQ)     │
 └─────────────────────────────────────────────────────────────┘
```

**三条**已冻结事实（本轮**不重新裁决**，只引用）：

| # | 事实 | 来源 |
|---|---|---|
| F-1 | 外环**位于 `controllers/position`**；**高度环也归该包**（级联），不另建 `controllers/altitude` | §3 目录映射 + **CF-7** |
| F-2 | 外环输出**两路**：**姿态参考**（给姿态环）与**总推力 `T_cmd`**（给混控） | §5.1 |
| F-3 | 外环的**上游形式**是"**三维力向量 + 偏航角**"；其上位对象是 `AttitudeReference` | **AC-6 ④** |

> **AC-6 ④ 原文**：「参考的正式向量定义（`state_definition.md` SD-1）在本平台取
> `(q_ref_wb, ω_ref_ff)`；其'三维力向量 + 偏航角'的上游形式属 `controllers/position`
> 的接口，不在本文范围。」
> —— 即 Phase 3A **已把外环接口的形态指向"力向量 + 偏航角"，但把它留给 Phase 4 定义**。
> 本文正是完成这件事。SD-1 的**文档同步**仍属 `P3A-O-1`（未决，见 §12）。

---

## 2. 冻结对象清单（P4-I：接口对象）

命名遵循既有约定：SI 单位后缀、Body FLU / World ENU 显式标注（D-001/D-002/D-054 平台纪律）。

### 2.1 对象总表

| 对象 | 角色 | 字段（**签名级**） | 新增? |
|---|---|---|---|
| **`PositionReference`** | 外环**输入** | `position_ref_world_m` · `velocity_ref_world_mps`(opt) · `acceleration_ref_world_mps2`(opt) · `yaw_ref_rad` · `yaw_rate_ref_radps`(opt) | **新** |
| **`AltitudeReference`** | 高度通道**输入** | `altitude_ref_m` · `climb_rate_ref_mps`(opt) · `acceleration_ref_mps2`(opt) · **`yaw_ref_rad`（必填）** | **新** |
| **`AttitudeReference`** | 姿态环**输入** | `q_ref_wb` · `omega_ref_ff_body_radps`(opt) · `alpha_ref_body_radps2`(opt) | 已冻结（D-041） |
| **`OuterLoopCommand`** | 外环**输出**（两路合一） | `attitude_reference: AttitudeReference` · `total_thrust_N: float` | **新** |
| **`Wrench`** | rate 环输出 / mixer 输入 | `total_thrust_N` · `torque_body_Nm` | 已冻结 |

> **`OuterLoopCommand` 的存在理由**：§5.1 的外环输出是**两路信号**，但契约上必须作为
> **一次原子决策**交付——因为推力**大小**与姿态**方向**共同构成那个"三维力向量"
> （`F_w = T · R_wb(q_ref) · ẑ_b`，§3）。分两次交付会让调用方有机会配错"上一周期的方向 +
> 这一周期的大小"。**它不是** `AttitudeCommand` 的扩展：`AttitudeCommand` 是**环间**对象
> （attitude → rate，D-041），`OuterLoopCommand` 是**外环 → 编排**对象，两者不得合并。

### 2.2 P4-I 条款

**P4-I-1（`PositionReference` 语义）**
1. `position_ref_world_m`：**World ENU**，m，**必填**（`shape (3,)`）。参考不含姿态。
2. `velocity_ref_world_mps` / `acceleration_ref_world_mps2`：**World ENU**，m/s、m/s²，
   **可选**；**缺省 = 显式零**（沿用 AC-9b / RC-FF3 的"缺省即零、绝不沿用上次"语义）。
3. `yaw_ref_rad`：**标量**，rad，**必填**——偏航是外环的**独立自由度**（§3.3），
   它不进入位置误差。**不接受**欧拉角三元组（姿态环禁欧拉角内部状态，§3 目录映射）。
4. `yaw_rate_ref_radps`：**可选**，rad/s，缺省 = 显式零。
5. 与 AC-6 ④ 的一致性：`(position_ref, yaw_ref)` **就是**SD-1 所记的 `[p_ref, ψ_ref]`。

**P4-I-2（`AltitudeReference` 语义）**
1. `altitude_ref_m`：**标量**，m，**World ENU `z` 轴向上**（D-001）——即高度直接就是 `z` 分量。
2. `climb_rate_ref_mps` / `acceleration_ref_mps2`：**可选**，缺省 = 显式零。
3. **高度环与位置环共用 `controllers/position`**（F-1 / CF-7）：`AltitudeReference` 是
   `PositionReference` 在竖直通道上的**特例视图**，不是独立子系统。
4. `altitude_m` 可从 `QuadState.position_world_m[2]` 或既有属性 `QuadState.altitude_m` 取得
   （**只读**，不新增状态字段）。
5. **`yaw_ref_rad`：标量，rad，必填**（**Phase 4-3 裁决 `P4-2-O-8`；Phase 4-4 同步**）。
   * **为什么必填**：约束要求外环输出**保持 `OuterLoopCommand`**，而它**必须**含
     `AttitudeReference`（`P4-I-3.2`），其 `q_ref_wb` 需要偏航取向（`P4-AT-2`/`P4-AT-3`）。
     若本对象不携带偏航，外环**只能**假定 `ψ_ref = 0`，把一个**参考自由度静默钉死**，
     且调用方**无法**表达"定高同时保持航向"这一最基本的定高需求。
   * **不同步水平字段**：`AltitudeReference` **不**携带 `position_ref_world_m` 等水平量。
     若携带，它与 `PositionReference` 就**等价**了，两个类型便失去意义；
     保留两个类型的价值正是"**用类型表达限制**"——它在类型层面**无法**表达水平需求。
     一致性（`P4-CP-2`）不依赖类型相同，而依赖"共享块唯一实现"。
   * 校验：有限即可，**不设范围**（偏航是周期量，`±π` 之外亦合法）。
   * **修订说明**：本条第 5 项为 **Phase 4-4 补齐**。原先（D-056 原文）本表**漏列**该字段，
     与 Phase 4-3 的裁决不一致；该缺口曾登记为 `P4-3-O-2`，**现已关闭**。

**P4-I-3（`OuterLoopCommand` 语义与不变量）**
1. `total_thrust_N`：**标量 `float`**，**N**，**沿 `+z_b`**，**必须 `≥ 0` 且有限**。
   - **符号**：与 `Wrench.total_thrust_N` **完全一致**（`core/mixer` 的冻结 docstring：
     "`total_thrust_N` acts along `+z_b`"），也与刚体动力学 D-19 的推力方向一致。
   - **不得为负**：`T < 0` 意味着拉力，本平台**没有**该执行机构（电机只能正转给出
     沿 `+z_b` 的推力；`omega_min ≥ 0`）。**故 `T < 0` 是构造期错误，不是饱和**（P4-F-2）。
2. `attitude_reference`：**必须是**一个**单位**四元数 `q_ref_wb`（语义 `b_ref → w`，AC-6）。
3. **一致性不变量（本契约的核心）**：`attitude_reference` 的 `+z_b_ref` 指向
   **期望总推力方向**。即令 `b_ref_w = R_wb(q_ref_wb) · ẑ_b`，则期望施加力
   `F_cmd_w = total_thrust_N · b_ref_w`（§3.2）。**方向与大小必须来自同一次决策**。
4. **本对象不携带力矩**——力矩属速率环（D-041 / AC-10）。

---

## 3. 推力通道契约（P4-T，本次显式定义）

> **为什么必须定义**：RC-8 规定速率环**原样透传** `total_thrust_N`；`Wrench` 的
> `total_thrust_N` 由**调用方**提供。在 Phase 3B 中"调用方"是验证层，其推力取自
> **物理平衡 `T = m·g`**（D-053 ②）——那是**验证捷径**，不是控制律。
> 于是"**谁产生 `T_cmd`、它是什么量、饱和归谁**"在接口上一直是**空档**。
> 本节把它补上。

### 3.1 P4-T-1：**归属**——外环是推力通道的**唯一所有者**

1. `total_thrust_N` 的**决策者**是外环（`controllers/position` 的**高度通道**）。
2. 速率环**只透传**（RC-8），姿态环**不产生**推力（D-041 / AC-10）。
3. **混控不做控制补偿**（D-033）：它把 `(T_cmd, τ_cmd)` 映射到旋翼指令，
   **不**为了改善姿态而改写 `T_cmd`。
4. 因此 `T_cmd` 沿链路 `position → pipeline(透传) → rate(透传) → Wrench → mixer`
   **数值不变**，直到混控的**可实现性判定**。

### 3.2 P4-T-2：**"三维力向量 + 偏航角"的显式桥接**（落实 AC-6 ④）

外环的上游形式是"三维力向量 + 偏航角"。本契约把它与下游 `(T_cmd, q_ref_wb)` 的
关系**显式写死**，使两个表示**可互相复原**：

```
[公式 P4-F1]  b_ref_w = R_wb(q_ref_wb) · ẑ_b            （参考推力方向，单位向量）
[公式 P4-F2]  F_cmd_w = total_thrust_N · b_ref_w        （期望施加力，World ENU，N）
[公式 P4-F3]  total_thrust_N = ‖F_cmd_w‖                （幅值，恒 ≥ 0）
[公式 P4-F4]  b_ref_w = F_cmd_w / ‖F_cmd_w‖  （当 ‖F_cmd_w‖ > 0）
```

1. **P4-F3 解释了为什么 `total_thrust_N` 天然非负**：它是力向量的**模长**。
   这同时说明 `T < 0`（P4-I-3.1）**不可能**由"力向量 + 偏航角"形式产生。
2. **P4-F4 在 `‖F_cmd_w‖ = 0` 处退化**：方向**未定义**。此时契约要求
   `q_ref_wb` 保持**有效单位四元数**（**不得**为 `NaN`/零四元数），
   其值**由外环自行决定**（例如保持当前姿态或上次参考），并**显式上报**（P4-F-4）。
   —— 这是"退化为零推力"而非"退化为未定义姿态"。
3. **P4-F4 的零模长不改变 `q_ref_wb` 的**单位性**要求**（AC-6 ③：调用方可防御性重归一化）。

> **口径统一**：外环可以与上游"力向量"形式对话，但它交给内环的**永远是**
> `(AttitudeReference, total_thrust_N)` 这一对（F-2）。**禁止**在接口上暴露
> `R_wb` 矩阵（姿态的内部表达已冻结为四元数，§3 目录映射"不使用欧拉角"）；
> 需要方向时由 `q_ref_wb` 派生（P4-F1）。

### 3.3 P4-T-3：**饱和语义**——外环饱和，混控判定

| 层 | 职责 | 输出 |
|---|---|---|
| **外环** | 对**指令幅值**做饱和（上限来自 `control.limits.max_thrust_N`，D-049） | **已饱和的** `T_cmd` |
| **速率环** | **不**改 `T_cmd`（RC-8） | 原样透传 |
| **混控** | `(T_cmd, τ_cmd)` 的**可实现性判定**（SA-3 缩放 / `AllocationFailure`） | 旋翼指令或失败 |

1. **`max_thrust_N` 的消费者是外环**：`ControlLimits.max_thrust_N` 的冻结 docstring 已写
   "it bounds the *collective thrust* channel, which belongs to the outer loop
   (`controllers/position`, Phase 4)"。本契约**确认**该归属。
2. **不重复判定**：`max_thrust_N` **不是**混控的 clip。混控的可行域由
   `omega_min/omega_max`、`kT`、`kQ`、几何**自行推导**（FB-1 禁止用逐分量截断
   修复不可实现的请求）。外环的 `max_thrust_N` 是**指令整形**，两者**不得互相替代**。
3. **外环饱和必须上报**：外环需要自己的饱和标志（类比 `AttitudeSaturationFlag` /
   `SaturationFlag`），**不得静默**。**标志名与字段属本阶段之后**（P4-O-3）。
4. **饱和不等于失败**：外环给出的是**能力内最接近**的合法指令，随后仍走混控判定。
   "外环已饱和"与"分配失败"是**两个独立事件**，日志必须能区分。

### 3.4 P4-T-4：**`max_thrust_N = null` 的语义（CL-1 延续）**

1. 现状 `max_thrust_N: float | None = null` 是**诚实表示**（CL-1 / D-049），本轮**不填值**。
2. **契约**：`null` ⇒ **外环不做幅值饱和**（无上界可用），并**必须**在状态中上报
   "未配置幅值上界"（不得假装已饱和或未饱和）。
3. **不阻塞**：`null` 不会使 Phase 4 的接口无法实现——外环可以照常产生 `T_cmd`；
   只是"是否触及上界"这一判断**不可用**。这与 Phase 3B 之前 `control.rate = null`
   导致的**硬阻塞**（V1）**性质不同**，故**保持可选**是自洽的。

### 3.5 P4-T-5：**悬停前馈的归属**（D-042 的兑现）

1. **归属：外环**。AC-9b 的裁决理由已写明——"推力前馈归外环（`controllers/position`，
   Phase 4）"；D-042 删除 `w_ff` 也正因如此。
2. **前馈量需要被注入**：悬停前馈形如 `m·g/cos(倾角)`，故外环需要**质量**与**重力**。
   两者是**物理参数**（属 `quad_params.yaml` 的 vehicle 组），
   **必须注入**，**禁止**外环读文件或依赖 `ParamLoader`（D-038 / A7）。
   —— 注入载体（是否新增一个"外环常量组"）**未决**：**P4-O-1**。
3. **本阶段不定义前馈公式的细节**（属控制律数学，§0）；只冻结**归属**与**注入方式**。

---

## 4. 时序与调度（P4-S）

### 4.1 P4-S-1：三环速率层级

| 环 | 周期 | 现状 |
|---|---|---|
| position / altitude（外环） | `dt_position_s` | **新增概念**（见 P4-S-2） |
| attitude + rate（内环，`ControllerPipeline`） | `dt_control_s = 1 / control_rate_hz` | **已冻结**（D-035，100 Hz ⇒ 0.01 s） |
| 物理积分 | `dt_physics_s` | **已冻结**（0.001 s） |

1. **外环周期 > 内环周期**（外环更慢）。**禁止**外环比内环快：
   外环的输入（位置/速度）来自物理状态，其带宽受内环姿态响应限制。
2. **具体外环频率数值不在本阶段**（属控制律/数值设计，**P4-O-2**）。

### 4.2 P4-S-2：`dt` 的所有权——**与 D-035 同构**，不外推

1. D-035 的原则是：**每个环的 `dt` 在注入点唯一拥有，派生自速率，不落盘**。
2. 外环 `dt_position_s` **同理**：由外环的注入点拥有，**派生**自一个速率
   （拟名 `position_rate_hz`），**不进入 `quad_params.yaml`**（`quad_params` 只放物理量，
   §3 目录映射已冻结"数值方法参数放 `simulation_params.yaml`"）。
3. **本阶段不决定** `position_rate_hz` 落在 `simulation_params.yaml` 还是别处
   （**P4-O-2**）。冻结的只是**原则**：外环 `dt` **必须显式声明并校验**，
   与 `ControllerPipeline._check_dt` 的**响亮失败**风格一致（复用同一模式，不发明新风格）。
4. **`dt` 不进入 `PositionReference`**：参考是"目标"，`dt` 是"方法"，二者不混（D-011/D-023 的精神）。

### 4.3 P4-S-3：外环的**采样保持（sample-and-hold）**语义

这是内外环**不同速率**带来的唯一实质接口后果，必须显式冻结：

1. 外环在**自己的**周期上计算一次 `OuterLoopCommand`（P4-I-3）。
2. 内环在**每一个** `dt_control_s` 上消费**最近一次**外环命令——
   `ControllerPipeline.step` 已要求每步显式给出 `total_thrust_N` 与 `reference`
   （**签名已冻结**，D-052），故"保持"**由调用方实现**，管道**不需要**改动。
3. **保持期内 `q_ref_wb` 冻结**：外环不更新时，内环**重复使用**同一姿态参考。
   这**不是**"沿用上次以实现微分"（RC-U10 禁止的是**对参考差分**），
   参考角速度**只能**来自外环显式给出的 `omega_ref_ff_body_radps`（AC-9b）。
4. **禁止内环猜外环周期**：内环**不得**用 `dt_control_s` 去推算外环参考的变化率。
5. **本阶段不实现**保持层（无代码）；只冻结语义，使将来的编排层有唯一正确行为。

### 4.4 P4-S-4：一个外环周期内的调用顺序

```
外环周期开始
  1. 读状态（只读）：position_world_m, velocity_world_mps, attitude_wb, ...
  2. 读参考：PositionReference / AltitudeReference
  3. 计算 -> OuterLoopCommand{attitude_reference, total_thrust_N}
  4. 上报外环饱和/退化标志
内环周期 ×N（N = dt_position_s / dt_control_s，须为整数或由编排层明确处理）
  5. ControllerPipeline.step(state, reference=held.q_ref..., total_thrust_N=held.T, dt_control_s)
     -> Wrench
  6. core/mixer.allocate(wrench, ...) -> AllocationResult | AllocationFailure
  7. 积分 / 记录
```

> **N 的整数性**（步骤 4）：若两周期不整除，编排层必须**显式**处理（重新采样或允许
> 非整数累加）。**本阶段不裁决**采用哪种（**P4-O-4**），但**禁止**静默取整。

---

## 5. 分层与依赖（P4-B）

**P4-B-1（依赖方向）** 外环位于 **L3**，只可**向下**依赖 `core/state`、`core/params`
（类型）、`controllers/reference`；**不得** import `core/dynamics` 的积分细节（A4 / D-038）、
**不得** import `core/motor` 或 `core/mixer`（A2：那是它的下游）。
**不得**读文件（A7：唯一文件系统访问点是 `core/params`）。

**P4-B-2（外环不消费 `AllocationFeedback`）** 按 **D-034 / AT-36**，
`AllocationFeedback` 的**唯一**消费者是速率环。外环**不接收**该对象。
> **诚实标注**：外环自身若有积分项，其抗饱和需要**某种**机制；该机制**不得**通过
> 把 `AllocationFeedback` 路由到外环来实现。**属控制律设计**（本轮范围外），
> 在此**登记为约束**（**P4-O-3**）。

**P4-B-3（外环不产生旋翼指令）** 外环的出口是 `OuterLoopCommand`；
旋翼指令**只能**由 `core/mixer` 产生（§3 目录映射：`controllers/position` 明确"不直接产生旋翼指令"）。

**P4-B-4（无墙钟）** 全程禁止墙钟时间（`forbid_wall_clock`，平台级）；
时间只来自"步序号 × 步长"。

**P4-B-5（参考不进入 `QuadState`）** AC-6 ② 已冻结：参考是**接口参数**，不是状态
（13 维状态已冻结）。外环**不得**要求扩充 `QuadState`。

---

## 6. 错误语义（P4-F）

| # | 条件 | 行为 | 理由 |
|---|---|---|---|
| **P4-F-1** | `position_ref_world_m` 形状 ≠ `(3,)` / 非有限 | **构造期 `ValueError`**（与 `AttitudeReference` 一致） | 形状错误是编程错误，不是运行时工况 |
| **P4-F-2** | `total_thrust_N < 0` 或非有限 | **构造期 `ValueError`**。**不得**视为饱和、**不得**静默 `clip` 到 0 | `T<0` 在本平台**不可表示**（P4-I-3.1）；`clip` 会掩盖符号错误 |
| **P4-F-3** | `q_ref_wb` 零范数 / 非有限 | **构造期 `ValueError`**（`AttitudeReference` 已有此行为：C-13） | 零四元数无姿态可复原 |
| **P4-F-4** | `‖F_cmd_w‖ = 0`（零推力） | **不是错误**：`T_cmd = 0`，`q_ref_wb` 保持有效单位四元数（由外环决定），**显式上报**退化 | 力向量的**方向**未定义，但姿态本身仍必须合法（§3.2） |
| **P4-F-5** | 外环触及幅值上界 | **不是错误**：返回边界值 + **饱和标志**（P4-T-3.3） | 饱和是工况，不是缺陷；SA-3 精神：缩放而非报错 |
| **P4-F-6** | `max_thrust_N = null` | **不是错误**：不做幅值饱和，上报"上界未配置"（P4-T-4.2） | CL-1：`null` 是诚实表示 |
| **P4-F-7** | 外环 `dt` 与编排层期望不一致 | **`PipelineStepError` 式响亮失败**（P4-S-2.3） | 复用 D-035 的既定风格，不发明新异常族 |
| **P4-F-8** | 混控不可实现 | **`AllocationFailure`**（已冻结，AS-4 / D-024）；外环**不介入** | 外环**看不到**该失败（P4-B-2），故不可能"修复"它 |

> **不变量**：外环**永远不抛运行时异常**。以上仅 P4-F-1/2/3/7 是**构造期/边界**错误，
> 其余都是"正常工况下的已知退化"。这保证闭环即使在饱和与零推力下也**可继续**并**留痕**。

---

## 7. 退化语义汇总（P4-D）

| 退化 | 契约行为 | 条款 |
|---|---|---|
| 零位置误差 / 零参考速度 | 外环输出"保持"指令（具体值属控制律）；接口不特殊化 | — |
| **零推力需求** | `T_cmd = 0`，方向未定义 ⇒ `q_ref_wb` 由外环决定并保持单位性 | P4-F-4 |
| **`max_thrust_N = null`** | 不做幅值饱和 + 上报"上界未配置" | P4-T-4 |
| **幅值饱和** | 返回边界值 + 饱和标志（区别于分配失败） | P4-T-3 |
| **参考缺省项** | 一律**显式零**，**绝不**"沿用上次" | P4-I-1.2 / P4-I-2.2 |
| **参考缺失（必填项）** | 构造期错误 | P4-F-1/3 |
| **外环命令在保持期内** | **冻结**重复使用；参考角速度**不**由内环差分产生 | P4-S-3 |
| **`dt` 不整除** | 编排层**显式**处理；**禁止**静默取整 | P4-S-4 |

---

## 8. 与已冻结契约的**兼容性核对**（不修改，只核对）

| 已冻结对象 | 本契约是否要求改动 | 结论 |
|---|---|---|
| `AttitudeReference`（D-041） | **否**——外环直接产出它，字段完全够用 | ✅ 兼容 |
| `AttitudeCommand`（D-041） | **否**——属环间对象，外环不接触 | ✅ 兼容 |
| `AllocationFeedback`（D-034） | **否**——外环不消费（P4-B-2） | ✅ 兼容 |
| `ControllerPipeline.step`（D-052） | **否**——签名已要求 `reference` 与 `total_thrust_N` | ✅ 兼容（见下注） |
| `core/mixer.Wrench`（D-022/F3） | **否**——`total_thrust_N` 沿 `+z_b`，符号一致 | ✅ 兼容 |
| `core/state.QuadState`（13 维） | **否**——`position_world_m`/`velocity_world_mps` 已在 | ✅ 兼容 |
| `control.limits.max_thrust_N`（D-049） | **否**——只确认其消费者是外环 | ✅ 兼容 |
| 姿态环无积分（D-036） | **否**——外环积分不外推到姿态环 | ✅ 兼容 |

> **关于 `ControllerPipeline` 的注**：该管道是**内环**（姿态+速率）的边界，冻结于 D-052。
> 外环**不进**该管道。**"外环如何与 `ControllerPipeline` 组合"**（是新增一条外层编排，
> 还是扩展 D-052 的管道为四段）**是一个真实的开放设计问题**，且触及**已冻结**的 D-052
> ——**本阶段不裁决**，登记为 **P4-O-5**。本契约只保证**不要求**改动管道签名。

---

## 9. 接口签名（签名级，不含实现）

> 仅给出**调用形状**，不给出方法体、不给出增益、不给出状态字段。
> 具体方法名与 `status()` 形状属实现阶段（**P4-O-6**）。

```text
# controllers/position/（外环：位置通道 + 高度通道，同一包，CF-7）

PositionController.update(
    *, state: QuadState, reference: PositionReference
) -> OuterLoopCommand
    # 只读 state；无 feedback 参数（P4-B-2）
    # dt 由注入点拥有（P4-S-2），不进签名（与 RateController 的注入方式一致）

PositionController.status() -> PositionControlStatus      # 形状未定（P4-O-6）
    # 至少须能上报：外环饱和、零推力退化、幅值上界未配置

AltitudeController.update(
    *, state: QuadState, reference: AltitudeReference
) -> OuterLoopCommand                                   # 同样只产 (q_ref, T)
```

**统一约定（继承内环）**
1. **关键字专用（`*`）**：所有 `update` 参数必须关键字传递——与
   `AttitudeController.update` / `RateController.update` / `ControllerPipeline.step` 一致。
2. **注入而非读取**：构造期只接受**已注入**的配置对象（D-038）。
3. **只读状态**：`state` 只读，外环**不写** `QuadState`（P4-B-5）。
4. **无 `reset()` 之外的状态泄露**：外环若有积分，重置必须**显式**
   （RC-I5 的同一原则）。

---

## 10. 新增契约条目索引

| 组 | 条目 | 主题 |
|---|---|---|
| **P4-I** | I-1 / I-2 / I-3 | 接口对象：`PositionReference` / `AltitudeReference` / `OuterLoopCommand` |
| **P4-T** | T-1 … T-5 | 推力通道：归属 / 力向量桥接 / 饱和 / `null` 语义 / 悬停前馈归属 |
| **P4-S** | S-1 … S-4 | 时序：速率层级 / `dt` 所有权 / 采样保持 / 调用顺序 |
| **P4-B** | B-1 … B-5 | 分层：依赖方向 / 不消费反馈 / 不产旋翼指令 / 无墙钟 / 参考不入状态 |
| **P4-F** | F-1 … F-8 | 错误语义 |
| **P4-D** | （§7 表） | 退化语义汇总 |
| **P4-O** | O-1 … O-6 | 开放项（§11） |

---

## 11. 未决事项（P4-O，**须负责人裁决或后续阶段决定**）

| ID | 事项 | 本文立场 | 若不裁决的影响 |
|---|---|---|---|
| **P4-O-1** | **外环常量（质量 / 重力）的注入载体**：是否新增一个"外环常量组"，还是复用既有 vehicle 组对象直接注入 | 必须**注入**（P4-T-5.2）；载体**不决定** | 外环无法算悬停前馈；但不阻塞接口冻结 |
| **P4-O-2** | **外环速率参数**（`position_rate_hz`）落在**哪个文件**、是否新增键 | 原则已冻结（P4-S-2）；**位置不决定** | 编排层无法确定外环 `dt` 来源 |
| **P4-O-3** | **外环的抗饱和机制**（外环若有积分，用何机制；`AllocationFeedback` 明确不得路由到外环） | 只登记约束（P4-B-2）；**机制属控制律** | 外环积分可能饱和；属后续阶段 |
| **P4-O-4** | **`dt_position_s / dt_control_s` 非整数时的处理**（重采样 / 允许非整数累加） | **禁止静默取整**（P4-S-4）；**方式不决定** | 编排层行为未定 |
| **P4-O-5** | **外环与 `ControllerPipeline` 的组合方式**：新增外层编排 vs 扩展 D-052 管道为四段 | **不裁决**（触及已冻结 D-052） | 集成方式未定；**可能需修订 D-052** |
| **P4-O-6** | **外环 `status()` 的具体形状与饱和标志命名** | 只要求"可上报饱和/退化/上界未配置"（P4-T-3.3） | 日志字段名未定 |

### 11.1 参数键集**候选**（仅供参考，**本阶段不裁决、不落盘**）

> 仅记录**形态**，供后续 schema 阶段使用；**不含数值**，**不修改**
> `AltitudeControlParams` / `PositionControlParams`（仍为显式空占位类）。

| 组 | 候选键（**形态**） | 单位 |
|---|---|---|
| `control.altitude` | `kp_altitude_*` / `kd_altitude_*` / （是否含积分待定） | 1/s、1/s² 等（**待定**） |
| `control.position` | `kp_position_{x,y,z}` / `kd_position_{x,y,z}` / `ki_position_*`? | **待定** |
| `control.limits` | `max_thrust_N`（**已有，保持 `null`**） | N |

> **注意**：`PositionReference.yaw_ref_rad` 是**输入**，不是参数；
> 偏航**跟踪增益**若需要，属 `control.position` 或独立通道（**待定**）。

---

## 12. 与既有开放项的交叉引用（**不关闭任何一项**）

| 既有开放项 | 与本文的关系 |
|---|---|
| `P3A-O-1`（SD-1 正式定义 / 文档同步） | 本文**落实**了 AC-6 ④ 所指的"外环上游形式"；`state_definition.md` §8.2 的 SD-1 行**仍未标记已解决**——**保持未决**，本轮**未**修改该文件 |
| `P3A-O-3`（`mixer_model.md` MI-3 形式化登记） | 本文 P4-T-5 引用其"前馈在控制器侧、分配前"的既定语义；**其登记仍待办** |
| `P3B1-O-1` / `P3B3B3-O-1`（惯量统一组合入口，**D-054 ③ 延期**） | 本文**未**处置；外环不涉及惯量。若 P4-O-1 决定新增"外环常量组"，**不得**顺带决定惯量入口 |
| `P3B3C-O-2`（饱和 + 失败工况级测试，延期至 Phase 6） | 本文 P4-T-3 的饱和语义**增加**了一个新的饱和来源（外环幅值），**扩大了**该待办的范围——已在 §11 P4-O-3 登记 |
| `P3B3D-O-1`（ADR 状态标注统一，延期） | 与本阶段无交互 |

---

## 13. 本阶段合规声明

| 约束 | 状态 |
|---|---|
| 只做接口契约（不含控制律数学） | ✅ 无增益、无推导、无饱和律形式 |
| **未写任何代码** | ✅ 无 `*.py` 改动 |
| 不修改 controller | ✅ 未动 |
| 不修改 mixer | ✅ 未动 |
| `AllocationFeedback` 不改 | ✅ 未动 |
| 不进入 altitude/position **实现** | ✅ 仅接口；未创建 `controllers/position/*.py` |
| 不改 `core/params/schema.py` | ✅ 空占位类保持原样 |
| 不改 `configs/**` | ✅ 未动 |
| 不新增依赖 | ✅ `pyproject.toml` 未动 |
| 不硬编码参数 | ✅ 本文不含数值参数 |

**基线可执行状态（未因本阶段变化）**：`pytest` **538 passed**、`ruff` 干净、
`mypy` 40 文件 0 问题（本阶段仅新增文档）。

---

## 14. 本阶段结束点

**本阶段到此停止。** 未实现任何外环代码（`controllers/position/*.py` = 0）。
下一步**取决于负责人裁决**：

1. 批准本文的契约条目（`P4-I` / `P4-T` / `P4-S` / `P4-B` / `P4-F` / `P4-D`）；
2. 裁决 §11 的 `P4-O-1…O-6`（尤其 **`P4-O-5`**：外环如何与已冻结的 `ControllerPipeline` 组合）；
3. 之后才进入外环**控制律设计**（数学），**再之后**才是编码。
