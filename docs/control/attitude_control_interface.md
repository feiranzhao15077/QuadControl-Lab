# 姿态控制接口设计 (Attitude Control Interface Design)

> **状态: FROZEN (Phase 3A 审核通过；Phase 3B-2 修订)**
> 文档版本: **`1.1.0`** ｜ 阶段: **Phase 3A — Attitude Control Interface Design**
> 审核裁决: **D-033…D-037**（见 [`phase3_decisions.md`](phase3_decisions.md) 与
> [`../architecture.md`](../architecture.md) §9/§10.4）
> 基线: `HEAD = 67abea4`（`config: freeze baseline quadrotor parameters`，Phase 2.6）
> 依据: `mixer_model.md` §6.4/§6.5（D-024/D-028）、`state_definition.md`（D-014）、
> `coordinate_convention.md`（D-001/D-002）、`parameter_management.md`（D-011/D-023）、
> `reference_projects/controller_design_reference.md` §10（A-01/A-02/A-03/A-22、D-032）
>
> **📌 修订记录（Phase 3B-2 审核指令 / D-042，版本 `1.0.0` → `1.1.0`）**
> 1. **新增 AC-9b**：`AttitudeCommand` 正式定义为
>    `{omega_ref_body_radps, alpha_ref_body_radps2}`（**不含** `Wrench` 字段，D-041）。
> 2. **删除**旧表述"姿态环可以直接产出前馈 `w_ff`（`Wrench`，例如悬停推力前馈 `m·g`）"
>    ——见 AC-10 第 3 条与 AC-11 的"两层前馈分工"。
> 3. **`controller → wrench → mixer` 架构约束原样保留**（D-033 / AC-11 主体未变）。
> 4. §3.4 接口草案与输出对象表同步；`feedback` 参数标注"本环不消费"（D-036 / AT-36）。
> 5. **未改动**：AC-7（误差四元数定义）逐字不变；AC-12…AC-22、AC-35…AC-39 判据不变。
>
> **本文只冻结接口，不实现控制算法。** 本文**不含** PID 实现、不含控制律代码、
> 不含仿真实验。本文（Phase 3A）**不修改** `core/`、`configs/`、`controllers/` 中的任何文件；
> 上述 §修订记录 是 Phase 3B-2 经负责人明文指令对**本文档自身**的修订。
> 本文出现的全部标识符（`AC-*` / `IF-*`）均为**本文档内部条款编号**，用于评审引用；
> 冻结生效时需由负责人登记为正式裁决 ID（见 §13）。

---

## 1. 范围与不做什么

### 1.1 本文冻结的内容

| 编号 | 冻结对象 |
|---|---|
| **IF-1** | 姿态控制器（`controllers/attitude`）的**输入契约**：四元数、机体角速度、姿态参考 |
| **IF-2** | 姿态控制器的**输出契约**：期望力矩 + 期望 wrench 接口（与 `core.mixer.Wrench` 同一对象） |
| **IF-3** | 与 `core/mixer` 的 `AllocationResult` / `AllocationFailure` 的**接口关系**（消费方向、可用字段、禁止行为） |
| **IF-4** | **anti-windup 反馈接口**的正式签名与语义（闭合 `mixer_model.md` MI-8 / `architecture.md` N-12） |
| **IF-5** | **参数归属**：哪些键属于 `control`（控制设计/调参），哪些属于 `simulation`（数值方法） |

### 1.2 明确不做（Phase 3A 范围边界）

* ❌ **PID 实现**（比例/积分/微分项的具体算式、增益整定、离散化实现）。
* ❌ **任何控制器代码**：`controllers/attitude/*.py` 文件数保持 **0**；本文不写函数体。
* ❌ **任何仿真实验**：不搭场景、不跑闭环、不产生 `results/` 产物。
* ❌ 不修改 `core/state`、`core/dynamics`、`core/motor`、`core/mixer` 的**任何**代码或冻结文档。
* ❌ 不修改 `configs/*.yaml`（§9 只**提议**键位，实际落盘属后续阶段）。
* ❌ 不实现 anti-windup 逻辑本身（本文只冻结接口；实现属 Phase 3B）。
* ❌ 不引入新的 `QuadState` 字段（CF-5 / D-014：13 维已冻结）。
* ❌ 不引入第三方依赖。

### 1.3 与既有裁决的层级关系

本文**不重新裁决**任何已冻结事项，只在既有冻结之上补齐"接口层"的最后一段空白。
冲突时的优先级：`docs/theory/` 冻结文档 > `docs/architecture.md` 决策记录（D-xx）>
本文（AC-*）。若本文与上游冻结冲突，**以上游为准并立即修订本文**。

---

## 2. 位置：姿态环在控制链中的坐标

```
                  q_ref, ω_ref_ff
   controllers/position ────────────────▶ ┌──────────────────────┐
   (Phase 4)                              │ controllers/attitude │
                                          │  (Phase 3B 实现)      │
   core/state (QuadState) ───────────────▶│  q_wb, ω_b           │
   (理想反馈, estimation.estimator=ideal)  └──────────┬───────────┘
                                                     │ ω_ref  (公式 AC-8)
                                                     ▼
                                          ┌──────────────────────┐
   AllocationFeedback (AC-12) ───────────▶│  controllers/rate    │
   (上一步分配结果)                         │  (Phase 3 内环)       │
                                          └──────────┬───────────┘
                                                     │ Wrench w = [T, τ] (公式 AC-6)
                                                     ▼
                                          ┌──────────────────────┐
                                          │  core/mixer.allocate │
                                          └──────────┬───────────┘
                                    AllocationResult │ AllocationFailure
                                                     ▼
                             feedback 回到 rate 环 / attitude 环（AC-13）
```

**层归属不变**（`architecture.md` §2/§3）：

| 环 | 包 | 输出 | 明确不做 |
|---|---|---|---|
| 姿态环 | `controllers/attitude` | **角速度参考 `ω_ref`**（本平台级联选择） | 不产生旋翼指令；不使用欧拉角作为内部状态 |
| 速率环 | `controllers/rate` | **期望 wrench `w`**（力矩 + 总推力分量） | 不产生旋翼指令（交 `core/mixer`）；不直接依赖 `core/dynamics` 积分细节 |

> **AC-1（分层原则）**：姿态环与速率环**分属两个包、各有独立接口**——不采用单包合并接口
> （`controller_design_reference.md` §10.1 第 1 条 / N-29）。
> **AC-2（表示原则）**：姿态表示只用**四元数**；**禁止欧拉角进入控制内部**
> （`state_definition.md` §5：欧拉角仅为派生输出；N-16/N-28）。
> **AC-3（依赖原则）**：控制层只依赖 `core/state`（状态容器与姿态代数）与 `core/mixer`
> 的**输出契约**，不依赖 `core/dynamics` 的积分细节，不自行装载参数
> （`architecture.md` 规则 A4/A6/A7）。

---

## 3. 输入契约（冻结）

姿态控制器的一次调用接收三类输入：**当前姿态相关状态**、**姿态参考**、**分配反馈**。

### 3.1 当前状态输入（来源：`core/state.QuadState`）

| 输入 | 类型 | 字段 | 单位 | 坐标系 | 说明 |
|---|---|---|---|---|---|
| 姿态四元数 | `np.ndarray` shape (4,) | `state.attitude_wb` | 无量纲 | 语义 **b → w** | 标量优先 `[w,x,y,z]`；Hamilton 约定（C-11/C-12） |
| 机体角速度 | `np.ndarray` shape (3,) | `state.angular_velocity_body_radps` | rad/s | **Body FLU** | 名称已含坐标系，无歧义 |

**AC-4（四元数输入约定）**
1. 输入为 **`q_wb`（body → world）**，与公式 C-9/C-17 的下标语义一致；
   **禁止**在控制层使用 `q_bw`（逆）而不加声明。
2. 控制器**必须按单位四元数使用**。调用方（仿真驱动/积分器）负责
   `renormalise_quaternion` 策略（`simulation_params.yaml`）；
   控制器可在入口做一次**防御性重归一化**，但**不得**写入状态（`QuadState` 不可变）。
3. 控制器**不得**把 `quaternion_norm_error` 当作可观测量用于控制律——它是数值质量监视量
   （M-06/S-41），不是物理测量。
4. **输入只取"姿态相关"分量**：`position_world_m` / `velocity_world_mps`
   **不得**进入姿态环接口（A-12：控制器接口只暴露必要状态；位置量属 `controllers/position`）。

**AC-5（角速度输入约定）**
1. 使用 **`ω_b`（Body FLU）**，与 `rigid_body_dynamics.md` 公式 D-19 / C-19 一致；
   **禁止**在未声明的情况下混用 `ω_w`（公式 C-21/C-22）。
2. 接口接受 `angular_velocity_body_radps` 而**不询问其来源**（理想直通 / 估计器 / 原始陀螺）——
   落实裁决 **Q-3 / D-032**（速率环数据源不绑定），使 Phase 5 引入估计器时**接口不变**。

### 3.2 姿态参考输入

| 对象 | 字段 | 单位 | 坐标系 | 来源 |
|---|---|---|---|---|
| 姿态参考 | `q_ref_wb` | 无量纲 | 语义 **b_ref → w** | `controllers/position`（Phase 4）/ 场景脚本 |
| 角速度前馈 | `omega_ref_body_radps` | rad/s | Body FLU | 参考模型（AC-11）/ 上位环 |
| （可选）角加速度前馈 | `alpha_ref_body_radps2` | rad/s² | Body FLU | 轨迹发生器；**v1 不要求** |

**AC-6（参考语义）**
1. `q_ref_wb` 是**期望机体系相对世界系的姿态**；它不是"误差"，误差由 AC-7 在控制器内部构造。
2. 参考量**不进入 `QuadState`**（13 维已冻结）。参考是接口参数，不是状态。
3. `q_ref_wb` 必须单位化（调用方保证；控制器可防御性重归一化）。
4. 参考的**正式向量定义**（`state_definition.md` SD-1）在本平台取
   **`(q_ref_wb, ω_ref_ff)`**；其"三维力向量 + 偏航角"的上游形式属
   `controllers/position` 的接口，不在本文范围。SD-1 的最终冻结需负责人确认（见 §13 `P3A-O-1`）。
5. **双覆盖（double cover）歧义**：`q` 与 `-q` 表示同一姿态。误差构造必须显式处理该歧义
   （AC-7 第 3 条），**禁止**让符号选择隐式依赖数组布局。

### 3.3 误差构造（接口层冻结，实现属 Phase 3B）

```
[公式 AC-7a]  q_err = q_wb* ⊗ q_ref_wb        （误差四元数，语义 b → b_ref）
[公式 AC-7b]  e_att = 2 · vec(q_err) ∈ ℝ³      （姿态误差向量，Body 表达）
[公式 AC-7c]  e_att ← −e_att   当 q_err.w < 0  （取最短路径，消除双覆盖歧义）
```
* **变量意义**: `q_wb*` 姿态逆（C-15/C-16）；`vec(·)` 取 `[x,y,z]` 分量；
  `e_att` 为小角度下近似等于"机体系下的姿态误差角向量"
* **单位**: 无量纲 / rad
* **坐标系**: 误差表达在 **b (FLU)**（等价于 `b_ref`，小误差下）
* **依据**: 公式 C-14（Hamilton 积）、C-15（共轭）、C-17（复合顺序判据：`b→w ⊗ w→b_ref`
  不可直接相消，故必须用 `q_wb* ⊗ q_ref_wb`）

> **AC-7d（误差度量可选形式）**：等价地可用 `e_att = 2·(q_err.w·I₃ + [vec(q_err)]×)…` 类
> 矩阵形式或 `R` 形式表达，**数学上等价**；本接口只冻结**语义与符号约定**，
> 不冻结实现选择。无论采用哪种形式，上表的"最短路径"与"Body 表达"两条必须成立。
>
> **AC-7e（几何量禁用）**：`e_att` 的构造**不得**经过欧拉角**往返**
> （N-16/N-28：欧拉角仅作派生输出，禁止进入控制内部）。
> 若实现需要"最大倾角"判断，只能由 `e_att` 或 `R_wb` 直接计算（Phase 4 的 A-04）。

### 3.4 输入集合（接口签名草案）

```python
# 仅接口草案：Phase 3A 不实现，controllers/ 下不产生任何 .py 文件
attitude_reference: AttitudeReference(
    q_ref_wb,                    # (4,)  无量纲, b_ref -> w
    omega_ref_ff_body_radps,     # (3,)  rad/s,  Body FLU          (前馈，缺失为 0)
    alpha_ref_body_radps2=None,  # (3,)  rad/s^2, Body FLU         (可选，缺失为 0)
)

controller_step(
    *,
    state,            # core.state.QuadState（只读）
                      #   消费 attitude_wb 与 angular_velocity_body_radps
                      #   （后者是速率前馈通道的代数依赖：ė_att = ω_ref − ω_b）
    reference,        # AttitudeReference
    feedback,         # AllocationFeedback | None
                      #   ⚠️ 本环**不消费**（D-036 无积分 ⇒ 无累积可冻结）；
                      #   唯一消费方是 controllers/rate（见 AT-36）
) -> AttitudeCommand  # = (omega_ref_body_radps, alpha_ref_body_radps2)  （AC-9 / AT-I1）
```

**AC-8（关键约束：全关键字参数）**
所有带单位的物理量一律**关键字传递**，避免位置参数顺序写错（`architecture.md` §6.2）。

---

## 4. 输出契约（冻结）

### 4.1 期望力矩与期望 wrench 接口

本平台的主接口是 **`core.mixer.Wrench`（已实现）**——控制器输出**物理量**，
不是归一化油门（`architecture.md` F2/F3、`state_definition.md` SD-2 / D-022）。

| 输出 | 类型 | 字段 | 单位 | 坐标系 |
|---|---|---|---|---|
| 期望总推力 | `float` | `Wrench.total_thrust_N` | N | 沿 **`+z_b`** |
| 期望机体力矩 | `np.ndarray` (3,) | `Wrench.torque_body_Nm` | N·m | **Body FLU** |
| 4 维向量形式 | `np.ndarray` (4,) | `Wrench.as_vector()` = `[T, τ_x, τ_y, τ_z]` | N / N·m | 同上 |

```
[公式 AC-9]   w = [ T , τ_x , τ_y , τ_z ]ᵀ          （= 公式 X-2，同一对象）
```

**AC-9b（`AttitudeCommand` 的正式定义，Phase 3B-2 裁决）**
姿态环的输出对象**正式冻结**为

```
[公式 AT-I1]   AttitudeCommand(
                   omega_ref_body_radps  : ℝ³,   # rad/s,  b   （必需）
                   alpha_ref_body_radps2 : ℝ³,   # rad/s², b   （可选，缺失为 0）
               )
```
* 即：姿态环输出 **角速度参考 + 角加速度前馈**，**不输出任何 `Wrench` 字段**。
* **本文此前出现的 `w_ff: Wrench` 表述已被删除**（详见 AC-10 第 3 条与
  `phase3b2_decisions.md` P3B2-1）。推力前馈归外环（`controllers/position`，Phase 4）。

**AC-10（输出边界）**
1. 控制器**只**输出 `Wrench`；**禁止**输出 `n = ω²`、`ω`、归一化油门
   （`mixer.allocator_output = "n_omega_squared"`，D-022：开方与分配都在下游）。
2. 控制器**不得**自行计算混控矩阵 `A` 或 `A⁻¹`，**不得**读取 `mixer.*`
   （`core/mixer` 才是分配的唯一实现处；`parameter_management.md` §3 禁止硬编码混控矩阵）。
3. **`Wrench` 的产生链固定为 `controller → wrench → mixer`**（D-033）：
   姿态环输出**角速度参考/角加速度前馈**（AC-9b），**期望力矩 `τ` 与总推力 `T` 由速率环产生**
   并由其在控制器侧**显式叠加前馈后**（AC-11）交给 `core/mixer`。
   > **已删除的旧表述**：Phase 3A 曾允许姿态环直接产出前馈 `w_ff`（`Wrench`，
   > 例如悬停推力前馈 `m·g`）。该表述**不再有效**：
   > ① 推力前馈属外环，姿态环写 `Wrench.total_thrust_N` 会使两个环同时写同一字段；
   > ② 姿态环的加性前馈只有**角加速度**一种，与速率环 FF-2 通道一一对应；
   > ③ 陀螺前馈 `ω_b × (I ω_b)` 由**速率环**产生（D-039 / `rate_controller_design.md` RC-U7），
   > 姿态环不得重复实现（否则过补偿）。

| 环 | 输出对象 | 字段 |
|---|---|---|
| `controllers/attitude` | `AttitudeCommand`（AC-9b） | `omega_ref_body_radps`（必需）、`alpha_ref_body_radps2`（可选，缺失为 0） |
| `controllers/rate` | `Wrench` | `total_thrust_N`、`torque_body_Nm` |

**AC-11（前馈叠加位置）— ✅ 已由 D-033 正式冻结**
前馈补偿（陀螺力矩补偿 `−ω_b × (I ω_b)`、参考模型加速度前馈等）**属于 controller 侧**，
固定在 **`controller → wrench → mixer`** 链路上：**在控制器内计算、显式叠加进 `Wrench`、
先于分配发生**，且**必须可关闭**并**可观测**。

> **D-033 明文追加**：`core/mixer` **禁止实现任何控制补偿**——分配器只做 `w → n` 的逆映射
> 与 SA-3 可行性处理（FB-1…FB-4 不变）。`mixer_model.md` §7 的开放项 **MI-3**
> 因此被冻结（其形式化登记见 `phase3_decisions.md` §8 `P3A-O-3`）。
>
> **两层前馈的分工（Phase 3B-1 / 3B-2 已冻结，AC-11 的精确化）**：
> * **速率环**（`controllers/rate`）：陀螺前馈 `ω_b × (I ω_b)`（开关 `control.rate.enable_gyro_ff`，
>   D-039）；它在此处**显式叠加进 `τ_cmd`**（`rate_controller_design.md` RC-U7）。
> * **姿态环**（`controllers/attitude`）：只输出**角加速度前馈** `alpha_ref_body_radps2`
>   （AC-9b），**不产生任何 `Wrench` 分量**，因此**不进入** "显式叠加进 `Wrench`" 这一步。
> * 共同的架构约束不变：一切前馈都在 **controller 侧**、**分配之前**合成（D-033 / AT-1）。

---

## 5. 与 `AllocationResult` / `AllocationFailure` 的接口关系（冻结）

控制器是分配器的**消费方**。分配器是纯函数、只返回两类结果，**不解释、不降级、不改 `w`**
（`mixer_model.md` §6.4 FB-1…FB-4 / D-024）。

### 5.1 可用字段（只读消费）

| 分配输出 | 字段 | 控制器/日志可用性 |
|---|---|---|
| `AllocationResult` | `status` (`"exact"` / `"scaled"`) | ✅ 可用于区分"原样实现"与"被缩放实现" |
| `AllocationResult` | `alpha` (float) | ✅ **连续量**，anti-windup 的首选反馈（AC-14） |
| `AllocationResult` | `requested_wrench` | ✅ 控制器自己下发的请求（原样带回） |
| `AllocationResult` | `achieved_wrench` | ✅ **实际兑现的 wrench**；指标计算必须用它（FP-3） |
| `AllocationResult` | `raw_allocation_n0` | ✅ 记录用（未缩放 `n⁰ = A⁻¹w`） |
| `AllocationResult` | `violation_index` | ✅ 记录用 |
| `AllocationResult` | `rotor_speed_squared_radps2` | ⛔ **控制器不得消费**（属 `core/motor` 的输入） |
| `AllocationFailure` | `requested_wrench` / `raw_allocation_n0` / `violation_index` / `failure_reason` | ✅ 记录用（四字段不可裁剪） |
| `AllocationFailure` | — | ⛔ **不存在 `rotor_speed_squared_radps2`**（AS-4：故意不可达） |

**AC-12（方向原则：控制器不得反向写回）**
控制器**只读**分配结果，**不得**修改 `Wrench`、**不得**改写参考量后当作原需求
（`mixer_model.md` §6.5 控制层第 ③ 条 / FB-4：不允许静默修改控制需求）。

### 5.2 关系规则

**AC-13（结果映射规则）**

| 上一步分配输出 | 控制器本步的合法反应 | 明文禁止 |
|---|---|---|
| `AllocationResult(status="exact")` | 正常控制；`achieved_wrench == requested_wrench` | — |
| `AllocationResult(status="scaled")` | 用 `alpha` / `achieved_wrench` 驱动 anti-windup；**记录** `alpha` 与 `violation_index` | 把 `scaled` 当作失败；用 `requested_wrench` 冒充已实现控制量 |
| `AllocationFailure` | ① **冻结速率环**本步积分累积；② 保持输出为**显式决策**（由速率环/上层选择"报告 / 减小需求"，见 §6.2）；③ 把四字段交给实验层记录 | ① 继续积分累积；② 自动 clip / 自动缩幅；③ 隐藏失败（只打 debug 日志）；④ 自动终止实验（NF-1…NF-3） |

**AC-14（"传连续量，不只传布尔"）**
分配 → 控制的回馈**必须携带连续量**（`alpha`、`achieved_wrench`），不得只传一个布尔量。
依据：`controller_design_reference.md` A-01（并采纳 PX4 自身 TODO
"send the unallocated value directly" 的方向）。布尔 `allocation_ok` 仅作为
**派生便捷标志**保留（`allocation_ok = isinstance(result, AllocationResult)`），
不作为唯一信息通道。

**AC-15（失败不得进入状态）**
`AllocationFailure` **不写入 `QuadState`**，也不得成为 `QuadState` 的新字段
（SD-6 / D-024：饱和越界信息属 `core/mixer` 的输出契约，13 维定义不变）。

**AC-16（层次归属）— ✅ 已由 D-036 修正并冻结**
* **姿态环**：**不持有积分项**（D-036：无积分姿态环）⇒ **不消费**本步分配反馈；
  `AllocationFeedback` **无需路由到姿态环**。姿态环仍须持有并暴露**自身**内部状态
  （参考模型状态、饱和标志）以供 A-03 / S-37 观测（AC-21）。
  > 原文"若姿态环自身持有累积状态则需回传"的**备选分支已被 D-036 取消**。
* **速率环**：`AllocationFeedback` 的**唯一必需**消费方，anti-windup 在此**必须**实现。
* **实验层**：`mixer_model.md` §6.5 要求记录 `timestamp` / `requested_wrench` /
  `raw allocation` / `failure_reason`；该义务**不属控制层**，本文只声明接口边界。

---

## 6. anti-windup 反馈接口（冻结；闭合 MI-8 / N-12）

`mixer_model.md` §6.5.2 已冻结**语义**（公式 X-25：`allocation_ok: bool`，
`False` 时控制器必须冻结积分累积），但签名列为未定（MI-8 / `architecture.md` N-12）。
本节冻结签名。

### 6.1 签名

```
[公式 AC-17]   controller_step(
                   state,          # core.state.QuadState（只读）
                   reference,      # AttitudeReference | RateReference
                   feedback,       # AllocationFeedback | None
               ) -> Wrench | AttitudeCommand
```

```python
# 接口草案（Phase 3A 不实现）
@dataclass(frozen=True, slots=True)
class AllocationFeedback:
    allocation_ok: bool              # 上一步分配是否成功（公式 X-25 语义，保留）
    alpha: float                     # 上一步 SA-3 缩放因子；成功时 α*=1 表示"原样实现"
    requested_wrench: Wrench         # 上一步请求（原样带回）
    achieved_wrench: Wrench | None   # 成功时实际兑现；失败时为 None
    failure_reason: str | None       # AllocationFailureReason 的值；成功时为 None
    step_index: int                  # 分配对应的仿真步序号（禁止墙钟时间）

    @classmethod
    def from_result(cls, result, *, step_index: int) -> "AllocationFeedback": ...
    # from_result 接受 AllocationResult | AllocationFailure（联合类型，AS-4）
```

**AC-18（字段语义，逐条冻结）**

| 字段 | 单位 | 语义 | 缺失/失败时的约定 |
|---|---|---|---|
| `allocation_ok` | — | 上一步是否成功（`True` = `AllocationResult`） | `feedback is None` 视为"无信息"，**按成功处理但禁止累积**（见 AC-20） |
| `alpha` | — | SA-3 缩放因子 `α*`（公式 X-22/X-23） | 失败时携带 `raw` 情形下的名义值 **不定义**；失败时置 `1.0` 并**必须**由 `allocation_ok=False` 判定，**禁止**用 `alpha` 判断成功与否 |
| `requested_wrench` | N / N·m | 上一步请求（`T` 沿 `+z_b`，`τ` 在 Body FLU） | 必填 |
| `achieved_wrench` | N / N·m | 上一步 `A·n`（成功时）；`status="scaled"` 时**不等于**请求 | 失败时为 `None`（**不得**伪造为 0 向量，否则等价于静默降级） |
| `failure_reason` | — | `NEGATIVE_COMPONENT` / `ZERO_COMPONENT_BELOW_IDLE_FLOOR` / `EMPTY_SCALING_INTERVAL` 之一 | 成功时为 `None` |
| `step_index` | — | 仿真步序号（`forbid_wall_clock: true`） | 必填；**禁止**墙钟时间戳 |

**AC-19（门控语义：冻结积分累积）**
> **适用范围（裁决 ④ / D-036）**：本条的**唯一**实施对象是 **`controllers/rate` 的积分项**——
> 姿态环为**无积分**环；其参考模型是**确定性参考发生器**（不是误差累积器），
> **不得**被分配反馈冻结（否则参考量会停止推进，破坏参考语义）。
1. `allocation_ok is False` ⇒ 本步**必须冻结**速率环的**全部积分累积项**
   （误差积分等自持累积量），并**保持**上一有效累积值（不清零、不衰减）。
2. `allocation_ok is True` 且 `alpha < 1`（`status="scaled"`）⇒ **条件积分（conditional integration）**：
   累积项是否更新必须由 `alpha`/`achieved_wrench` 显式判定，**禁止**无条件累加。
   本接口**只冻结"必须能判定"这一要求**，具体判据属 Phase 3B 算法设计。
3. **禁止**用"固定积分限幅"代替上述饱和感知机制
   （`controller_design_reference.md` N-18 / N-10：固定限幅无法区分"暂时饱和"与"长期饱和"）。
4. 门控必须是**纯函数式**的：同一 `(state, reference, feedback, controller_state)` 输入
   必得同一输出（P4 纯函数内核、P6 可复现）。

**AC-20（无反馈时的行为）**
`feedback is None`（如闭环启动的首步，或单元测试直接调用控制器）时：
控制器**不得**假定"曾经成功"从而放行累积；应视为**未确认**状态
（允许计算但**冻结速率环积分累积**，见 AC-19 适用范围），直到第一次有效
`AllocationFeedback` 到达。这条使 S-37 的验证不依赖驱动层实现细节。

**AC-21（控制器内部状态的可观测性）**
控制器的内部状态（积分项、参考模型状态、最近一次 `alpha`、饱和标志）
**必须可被取出**（`get_status()` 式只读查询），用于日志与 **S-37** 验证
（A-03）。同时：
* **禁止**把控制器内部状态并入 `QuadState`（CF-5/D-014、`controller_design_reference.md` §10.1 第 7 条）；
* 控制器内部状态的**初始化**必须是显式 API（不得依赖构造时刻的隐式零值语义之外的魔法）；
* 控制器**不得**缓存参数副本（`parameter_management.md` §9 反模式）。

**AC-22（时序约定）**
* 反馈量的时序为**上一步（已发生）**：第 `k` 步控制器使用第 `k−1` 步的分配结果。
  （与公式 X-25 "上一帧分配是否成功"一致。）
* 控制器内**禁止**使用墙钟时间；时间只能来自 `step_index × dt`（`forbid_wall_clock: true`）。
* 控制器步长 `dt_control_s` **不由控制层自行决定**（见 §9.2 参数归属）。

---

## 7. 控制周期与数据源（接口层冻结）

**AC-23（控制周期来源）— ✅ 已由 D-035 冻结**
`controllers/*` **不得**硬编码步长。控制周期由 `configs/simulation_params.yaml` 的
`control_rate_hz` **派生**：`dt_control_s = 1 / control_rate_hz`；物理步长为 `dt_physics_s`。
派生量**不存储**（`parameter_management.md` §6：只存不可推导的量）。
**裁决 ③（D-035）**：**不**在 `simulation_params.yaml` 新增任何控制子步键
（关闭 `P3A-O-2`）；`controllers/` 只**接收** `dt_control_s` 作为显式入参，不读文件（规则 A7）。
当前基线：`control_rate_hz = 100 Hz`、`dt_physics_s = 0.001 s` ⇒ `dt_control_s = 0.01 s`、
每控制步 10 个物理子步（均为派生值，不入 YAML）。

**AC-24（保持-零阶）**
控制器输出在一个控制周期内**保持不变**（zero-order hold），由仿真驱动层负责在
`dt_physics_s` 子步上重复下发；控制层**不自持**物理子步。

**AC-25（数据源可替换）**
姿态环的输入源在接口上是"状态或估计"，Phase 3 直接取真值（`estimation.estimator: "ideal"`，
A-12），Phase 5 换估计器**接口不变**（Q-3 / D-032）。
**在 A-12 成立期间，所有闭环结论必须显式声明"理想状态反馈"**
（`configs/quad_params.yaml` `estimation` 分组注记）。

---

## 8. 接口一致性：已有的硬约束（不得违反）

| 编号 | 约束 | 来源 |
|---|---|---|
| **AC-26** | 控制器输出**物理量**（N / N·m），不接受归一化油门 | F3、SD-2 / D-022 |
| **AC-27** | 旋翼级指令**只能**由 `core/mixer` 产生 | F2 |
| **AC-28** | 控制器**唯一**输入是参考量与状态（或其估计），**不得**读取仿真器内部量（真实风场等） | F1 |
| **AC-29** | 姿态环内部**不得**使用欧拉角状态，**不得**做欧拉角往返 | N-16 / N-28 |
| **AC-30** | 不得在控制器内打"符号补丁"（如 `-gyro.y`）——符号表已冻结 | N-26、`coordinate_system.md` §8 |
| **AC-31** | 控制器不得引入执行机构变化率限幅（slew rate）等**新状态**；13 维状态与"无执行机构状态"已冻结 | N-08、CF-5 / D-014 |
| **AC-32** | 控制器不修改 `QuadState`；`QuadState` 为 frozen dataclass，运行期不可写 | `core/state/state.py`、契约 C2 |
| **AC-33** | 控制器不做状态估计（属 Phase 5）；不做位置/高度控制（属 `controllers/position`，CF-7） | `architecture.md` §3 |
| **AC-34** | 不得引入第三方依赖；不得引入 RL/自适应/INDI 等控制器族 | N-20、`controller_design_reference.md` §9 |

---

## 9. 参数归属（冻结判据）

### 9.1 归属判据（三条，冲突时按序）

| 判据 | 内容 |
|---|---|
| **AC-35** | **是不是飞行器的物理事实？** 是 ⇒ `quad_params.yaml` 的物理分组（`body`/`frame`/`motor`/`environment`）。控制层**只读**，不得修改。 |
| **AC-36** | **是不是"必须固定才能复现"的数值方法选择？**（步长、积分器、种子、浮点类型、日志、四元数再归一化策略）⇒ `simulation_params.yaml`。 |
| **AC-37** | **是不是控制设计与调参结果？**（增益、参考模型带宽/阻尼、限幅、权重）⇒ **`quad_params.yaml` 的 `control` 分组**。**判据**：它是"控制器的设计选择"，**不是**数值方法；即使它"带时间量纲"（如 `ω_n [rad/s]`、`dt_control_s`），也不因此成为数值方法参数。 |

> **AC-37 的直接后果（重要）**：控制增益与参考模型参数**全部**留在
> `quad_params.yaml: control.*`，**不得**因为"带频率量纲"而搬进
> `simulation_params.yaml`。这就是裁决 **D-032 Q-2** 的落地：二阶参考模型的参数属
> `control` 参数，**不进** `simulation_params.yaml`（`architecture.md` D-032）。
> 该判据同时使 `parameter_management.md` 的 **V14**（键空间不得重叠）在控制层**无需跨文件不变量**。

### 9.2 逐项归属表

| 参数 | 分组/键（提议） | 归属 | 依据 |
|---|---|---|---|
| 姿态环增益（P/I/D 及前馈） | `control.attitude.*` | **control** | AC-37；键组已由 schema 冻结为 `attitude: Mapping[str, float] \| None` |
| 速率环增益（P/I/D） | `control.rate.*` | **control** | AC-37；schema 已有 `rate` 组 |
| 偏航权重（A-06，降低 `NEGATIVE_COMPONENT` 发生率） | `control.rate.yaw_weight`（提议） | **control** | AC-37；A-06（有量化收益） |
| 积分限幅 / 条件积分阈值 | `control.rate.*`（提议） | **control** | 属控制器设计，不是数值方法。**姿态环无积分 ⇒ 无 `control.attitude.*` 积分键**（D-036） |
| 参考模型带宽 `ω_n`、阻尼 `ζ`（A-02） | `control.attitude.reference_model_*`（提议） | **control** | **D-032 Q-2 明文裁决**：不进 `simulation_params.yaml` |
| 最大倾角 `max_tilt_rad` | `control.limits.max_tilt_rad` | **control** | schema 已存在（当前 `null`）；`state_definition.md` §7 |
| 最大推力 `max_thrust_N` | `control.limits.max_thrust_N` | **control** | schema 已存在（当前 `null`） |
| `dt_physics_s` / 积分器 / 种子 / `float_dtype` / 日志 | `simulation_params.yaml` 平铺键 | **simulation** | AC-36；SEP-1 |
| `control_rate_hz` | `simulation_params.yaml` | **simulation**（已存在） | 采样率是数值/调度选择 |
| `dt_control_s` | **派生**，不存储 | **不存储** | AC-23；§6 派生量纪律 |
| 质量 / 惯量 / `kT` / `kQ` / 力臂 / `ω_min` / `ω_max` / 重力 | 物理分组 | **物理（只读）** | AC-35；V14 禁止进入 simulation 文件 |
| 分配策略 `SA-3` / `allocator_output` | `mixer.*` | **物理文件（设计选择，只读）** | 已冻结（D-021/D-022），控制层不得改写 |
| 分配容差 `ALLOCATION_TOLERANCE_RADPS2` | `core/mixer/allocation.py` | **实现层常量** | CL-3；不属控制设计参数 |

### 9.3 提议的键名与单位（**待负责人确认后落盘**）

> 本节只**提议**键名/单位/量纲；Phase 3A **不修改** `configs/*.yaml`。
> **裁决 ⑤（D-037）**：`control` 分组**结构冻结、数值保持 `null`**；填值属 **Phase 3B**
> （届时需提升 `quad_params.yaml` 的 `meta.schema_version` 并新增 ADR）。
> 现行 `control.rate` / `control.attitude` 值为 `null`（V1：`null` 为硬错误）⇒
> **在增益填值前，装载器会按 V1 正确拒绝闭环运行**——这是**有意的阻塞**，不是缺陷。
> 见 `phase3_decisions.md` §6（`P3A-O-4` 已关闭）。

| 提议键 | 单位 | 量纲说明 | 备注 |
|---|---|---|---|
| `control.attitude.kp_att` | rad/s per rad → 1/s | 姿态误差 → 角速度参考 | 无量纲增益（误差为 rad，输出为 rad/s） |
| ~~`control.attitude.ki_att`~~ | — | — | **已由裁决 ④（D-036）取消**：姿态环**无积分项** ⇒ 不新增该键（见 `phase3_decisions.md` §6.3） |
| `control.attitude.kd_att` | 无量纲 | 速率前馈/阻尼权重 | 与速率环增益配合，避免双重阻尼 |
| `control.attitude.reference_model_omega_n_radps` | rad/s | 参考模型带宽 | **D-032 Q-2**：属 control |
| `control.attitude.reference_model_zeta` | 无量纲 | 参考模型阻尼比 | 同上 |
| `control.rate.kp_rate` | N·m·s/rad | 速率误差 → 力矩 | 物理量纲，但**不因此**归 simulation |
| `control.rate.ki_rate` | N·m/rad | 速率积分 → 力矩 | — |
| `control.rate.kd_rate` | N·m·s²/rad | 速率微分 → 力矩 | — |
| `control.rate.yaw_weight` | 无量纲，`(0, 1]` | 偏航通道权重 | A-06 |
| `control.rate.torque_limit_body_Nm` | N·m | 力矩分量限幅 | 控制器侧限幅，**不是** clip（FB-1 禁的是分配器 clip） |
| `control.rate.integral_limit_*` | 同对应积分量 | 条件积分上限 | AC-19 第 3 条：这是"饱和感知 + 上限"的组合，不是"固定限幅代替 anti-windup"；**仅速率环**（D-036） |

**AC-38（键名纪律）**
1. 单位后缀写入键名（`_radps`、`_Nm`、`_s`…）；角度一律弧度，**禁止** `_deg`
   （`parameter_management.md` §4.1）。
2. 带坐标系的量必须带 `_body` / `_world` 后缀（同上）。
3. 键的**新增**属 schema 变更 ⇒ 需提升 `quad_params.yaml` 的 `meta.schema_version`
   并新增 ADR（`parameter_management.md` §8）。**Phase 3A 不执行该变更。**
4. `meta.pending_items` 目前列出的 `control.rate / control.attitude / control.limits.*`
   正是本节待填项；Phase 2.6 已把物理组清空，控制组是**唯一**剩余待确认项
   （`configs/quad_params.yaml` `meta.pending_items`）。

**AC-39（派生量不存储）**
悬停推力、最大推力、推重比、混控矩阵、`dt_control_s` 等派生量**不得**写入任何 YAML
（`parameter_management.md` §6；V14）。

---

## 10. 验证要求（接口层；测试属 Phase 3B/3C）

本文冻结接口后，Phase 3 的验证条目（`validation_plan.md` §4.1 E1/E2、S-37）应至少覆盖：

| 编号 | 待验证内容 | 对应条款 |
|---|---|---|
| S-37（已冻结，待实现） | ① `allocation_ok=False` 时**不得**继续积分累积；② anti-windup 接口存在且语义正确；③ 实验层记录四字段；④ 不隐藏失败 / 不自动 clip / 不自动终止 | AC-13、AC-17…AC-22 |
| E1（角速率环） | `ω_ref` 阶跃/方波跟踪 | AC-8、AC-17 |
| E2（姿态环） | 滚转/俯仰/偏航角阶跃 | AC-7、AC-9 |
| 新增（建议登记） | ① 公式 AC-7a/c 的误差符号与最短路径在多组 `(q_wb, q_ref)` 上成立（含 `q ≈ −q_ref` 退化）；② `AllocationFeedback.from_result` 对两类结果都给出正确字段（含失败时 `achieved_wrench is None`）；③ 控制器输出经 `allocate` 后 `achieved_wrench` 与 `requested_wrench` 在 `α*=1` 时**逐分量相等**（与 S-42 互逆性衔接） | AC-7、AC-14、AC-18 |

**AC-40** 上述新增条目编号（S-xx/E-xx）**暂不自行分配**——编号空间属
`docs/validation_plan.md`，由负责人在评审时登记（见 §13 `P3A-O-5`）。

---

## 11. 追踪表：本文条款 → 上游冻结依据

| 本文条款 | 上游依据 |
|---|---|
| AC-1 / AC-2 | `controller_design_reference.md` §10.1 (1)(2)、N-29、N-16/N-28 |
| AC-3 | `architecture.md` A4/A6/A7 |
| AC-4 / AC-5 / AC-6 | `state_definition.md` S-1/S-2/§3、C-11…C-17、Q-3/D-032 |
| AC-7 | `coordinate_convention.md` C-14/C-15/C-17；`state_definition.md` §5 |
| AC-9 / AC-10 | `mixer_model.md` X-2、D-022、`parameter_management.md` §3、F2/F3 |
| AC-11 | `mixer_model.md` §7 MI-3（本条将其收敛为冻结） |
| AC-12…AC-16 | `mixer_model.md` §6.4（FB-1…FB-4）、§6.5（NF-1…NF-3）、D-024/D-028、SD-6、A-01 |
| AC-17 / AC-18 | `mixer_model.md` 公式 X-25、§6.5.2、MI-8、`architecture.md` N-12 |
| AC-19…AC-22 | D-028、N-18/N-10、S-37、A-03、`controller_design_reference.md` §10.1 (6)(7) |
| AC-23 / AC-24 | `simulation_params.yaml` `control_rate_hz`、`forbid_wall_clock`；`parameter_management.md` §6 |
| AC-25 | A-12、Q-3/D-032 |
| AC-26…AC-34 | `architecture.md` F1/F2/F3、N-08/N-16/N-20/N-26/N-28、CF-5/D-014、D-022 |
| AC-35…AC-39 | `parameter_management.md` §2/§3/§4/§6/§8、V14、D-011/D-023、D-032 Q-2 |
| AC-40 | `validation_plan.md` §4/§5 |

---

## 12. 本文与冻结文档的一致性核对（Phase 3A 自检）

| 检查项 | 结果 |
|---|---|
| 是否引入新的 `QuadState` 字段 | ❌ 无（13 维不变，SD-6 / CF-5） |
| 是否允许控制器产生旋翼级指令 | ❌ 无（F2：只有 `core/mixer` 产生 `n`） |
| 是否允许控制器自行计算混控矩阵 | ❌ 无（AC-10 第 2 条） |
| 是否允许 clip / 静默降级 / 自动终止 | ❌ 无（AC-13 明文禁止；FB-1…FB-4 / NF-1…NF-3） |
| 是否把控制增益搬进 `simulation_params.yaml` | ❌ 无（AC-37，与 D-032 Q-2 一致） |
| 是否存储派生量 | ❌ 无（AC-23/AC-39） |
| 是否修改任何既有文件 | ❌ 无（本文为新增文件；`core/`、`configs/`、既有 `docs/` 未改动） |
| 是否实现控制算法或仿真实验 | ❌ 无（本文无算法、无实验、无 `controllers/*.py`） |
| 是否与 `docs/theory/` 冻结公式冲突 | ❌ 无（只引用 S/C/X/D/M 系列公式，未重定义） |
| **Phase 3B-2 修订（v1.1.0）后**：是否仍满足上表全部条目 | ✅ 是：删除的只是姿态环 `w_ff` 接口表述；**架构约束、分配契约、参数归属判据均未改动** |
| **Phase 3B-2 修订是否静默改写冻结条文** | ❌ 无：新增 AC-9b + 修订处标注原因 + 标题块修订记录（D-042） |

---

## 13. 待负责人裁决（本阶段新增开放项）

> 编号沿用项目惯例的**建议 ID**，最终归属由负责人登记；其中已裁决项已同步至
> `docs/architecture.md` §9（D-033…D-037）与 §10.4。
> **⚠️ 编号消歧**：`P3A-O-*` 与 `architecture.md` §10.1 的历史 `O-1…O-8` 编号相同但内容不同。

**审核结果（Phase 3A）**：**P3A-O-2 / P3A-O-4 / P3A-O-6 已关闭**（裁决 ③④⑤ → D-035 / D-037 / D-036）；
**P3A-O-1 / P3A-O-3 / P3A-O-5 / P3A-O-7 未纳入本次裁决**，转入后续跟踪。
完整裁决文本见 [`phase3_decisions.md`](phase3_decisions.md)。

**后续阶段对本文件的影响（Phase 3B-1 / 3B-2）**：

| 后续裁决 | 对本文件的影响 | 位置 |
|---|---|---|
| **D-040**（速率环三轴独立） | §9.3 提议的 `control.rate.kp_rate`（N·m·s/rad）**被取代**为 `kp/ki/kd_{roll,pitch,yaw}`（1/s、1/s²、无量纲） | §9.2 / §9.3 |
| **D-039**（两个前馈开关） | `enable_rate_ff` / `enable_gyro_ff` 归 `control.rate`（本文件此前未列该二键） | `phase3b1_decisions.md` |
| **D-041 / D-042**（本次） | AC-9b 新增、旧 `w_ff` 表述删除 | 标题块修订记录 / AC-9b / AC-10 / AC-11 |
| **D-043** | `max_tilt_rad` 自 `control.limits` **迁入** `control.attitude`；新增 `max_yaw_rate_radps` | §9.2 / §9.3 |
| **D-036 → AT-21** | §9.3 提议的 `control.attitude.kd_att` **取消**（姿态环无 D 项）；`kp_att` 被三轴键取代 | §9.3 |

> 上述取代/取消的**完整键表**见
> [`attitude_controller_design.md`](attitude_controller_design.md) §9 与
> [`phase3b1_decisions.md`](phase3b1_decisions.md) §4.2、[`phase3b2_decisions.md`](phase3b2_decisions.md) §4.2。

| ID | 问题 | 状态 / 本文立场 | 若不裁决的影响 |
|---|---|---|---|
| **P3A-O-1** | 姿态参考的正式向量定义（`state_definition.md` SD-1）是否确认为 `(q_ref_wb, ω_ref_ff)` | ⏳ **语义已冻结**（按建议确认，AC-6）；`state_definition.md` §8.2 的 SD-1 行**尚未**标记为已解决 | 仅剩文档同步，接口无阻塞 |
| **P3A-O-2** | 是否在 `simulation_params.yaml` 新增"控制子步数"式键 | ✅ **已裁决（③ / D-035）**：**不新增**；`dt_control_s = 1 / control_rate_hz` **派生**（AC-23）；`baseline_id` 不变 | — |
| **P3A-O-3** | `mixer_model.md` MI-3（前馈叠加位置）是否冻结为"分配前、控制器侧、显式可关闭" | ✅ **语义已冻结（D-033）**；`mixer_model.md` §7 的 MI-3 行仍标"⚠️ 未定"，形式化登记待办 | 仅剩文档同步 |
| **P3A-O-4** | `control.*` 增益与键名的最终确认（数值 + `schema_version` 提升 + ADR） | ✅ **已裁决（⑤ / D-037）**：**结构冻结、数值保持 `null`**；填值属 Phase 3B。装载器按 V1 正确拒绝闭环运行——**有意的阻塞** | — |
| **P3A-O-5** | 新增验证条目编号（AC-7/AC-14/AC-18 对应测试） | ⏳ 未分配；编号空间属 `validation_plan.md` | S-37/E1/E2 的覆盖缺口暂无编号可追踪 |
| **P3A-O-6** | 姿态环是否持有积分项 | ✅ **已裁决（④ / D-036）**：**无积分姿态环**；积分相关补偿**仅允许**在 `controllers/rate`；`AllocationFeedback` 无需路由到姿态环（AC-16 已修正） | — |
| **P3A-O-7** | `status="scaled"` 时的条件积分判据（用 `alpha` 还是 `achieved_wrench` 逐通道） | ⏳ 建议 Phase 3B 决定；接口已保证两者都可用及其字段语义（AC-14 / AC-18 / D-034） | 不影响接口冻结，只影响实现 |

---

## 14. 附：本文不覆盖、留给后续阶段的内容

| 内容 | 归属阶段 |
|---|---|
| 姿态/速率环的实际控制律与增益整定 | **Phase 3B** |
| anti-windup 具体算法（条件积分 / 反算 / 观测器） | **Phase 3B** |
| 四元数姿态控制算法的选型（如 A-02 的非线性 + 二阶参考模型） | **Phase 3B** |
| `controllers/rate` 的独立接口文档 | **Phase 3B**（建议同目录 `rate_control_interface.md`） |
| 推力矢量 ↔ 姿态互解与倾角限制 | Phase 4（A-04） |
| 估计器协议与理想直通实现 | Phase 5 |
| 场景、指标、回归基线、`results/` 产物 | Phase 6 |
| 控制器实现代码（`controllers/*.py`） | 本阶段**明确不产生** |

---

> **审核结论（Phase 3A）**：IF-1…IF-5 五项冻结内容、`AC-11`、`AC-16`、`AC-17`、`AC-37`
> 均**已通过**；裁决 **③④⑤** 分别关闭 **P3A-O-2 / P3A-O-6 / P3A-O-4**。
> 本文状态已由「接口冻结稿 — 待评审」转为 **FROZEN**。
>
> 五项裁决登记为 `docs/architecture.md` 的 **D-033…D-037**，完整文本与依据见
> [`phase3_decisions.md`](phase3_decisions.md)。仍未闭合的开放项见该文件 §8
> （`P3A-O-1` / `P3A-O-3` / `P3A-O-5` / `P3A-O-7`）。
>
> **本阶段到此停止**：未实现任何控制代码（`controllers/**/*.py` = 0），未进入 Phase 3B。
