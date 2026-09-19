# PX4-Autopilot 控制架构分析

> **本文件性质**：**只做设计思想分析，不复制代码**。所有结论均标注证据来源（文件 + 符号），
> 未标注来源的段落是本项目的**推论或建议**，与上游实现区分。
>
> **研究对象版本（钉住）**：`PX4/PX4-Autopilot`，`main` 分支，
> commit **`c4e4ef98e9d7`**（分析时快照，见 `controller_design_reference.md` §0 的完整文件清单与哈希）。
>
> **合规声明**：本项目**未引入任何第三方依赖**，**未修改 `core/` 任何代码**，也未复制上游代码。
> 源码仅下载到仓库外的临时区用于阅读，`docs/reference_projects/` 内不含上游源码。

---

## 1. 总体分层：模块化任务 + 消息总线

PX4 的多旋翼控制不是"一个控制器类"，而是**三个独立模块**，各自有独立的参数组与
初始化，彼此**只通过 uORB 发布/订阅话题通信**，不直接互相调用：

| 模块 | 目录 | 输出话题（关键） |
|---|---|---|
| `mc_pos_control` | `src/modules/mc_pos_control/` | `vehicle_attitude_setpoint`（+ 推力矢量设定） |
| `mc_att_control` | `src/modules/mc_att_control/` | `vehicle_rates_setpoint`（机体角速率设定） |
| `mc_rate_control` | `src/modules/mc_rate_control/` | `vehicle_thrust_setpoint` + `vehicle_torque_setpoint` |
| `control_allocator`（库） | `src/lib/control_allocation/` | 执行机构设定（经 `ControlAllocation`） |

**设计要点**：环与环之间是**异步消息**而非函数调用。这带来两件事：

1. **每个环可以有自己的频率**，且模块可独立启停、独立日志；
2. 代价是**时序不确定**——下游读到的是"最近一次"的上游输出，存在抖动与延迟。

> **与 QuadControl Lab 的关系**：我们的 `P6` 原则要求**确定性定步长**（`simulation_params.yaml`
> 里 `forbid_wall_clock: true`），且状态方程是纯函数 `ẋ = f(x, u, d)`。因此我们**不采用**
> 消息总线，而是显式函数调用 + 显式 `params` 注入。这是刻意取舍，不是能力缺失。

---

## 2. 控制数据流（逐级证据）

```
position  →  attitude  →  rate  →  allocation  →  actuator
（PX4 四个环节分别位于三个模块 + 一个库，级间为 uORB 话题）
```

### 2.1 位置环 → 推力矢量 + 姿态设定

证据：`src/modules/mc_pos_control/PositionControl/PositionControl.hpp`

* `struct PositionControlStates` — 位置/速度等状态的**普通结构体**（非类）；
* `setPositionGains(const Vector3f &P)` → **位置环只有 P**（`_gain_pos_p`）；
* `setVelocityGains(P, I, D)` → **速度环是 PID**（`_gain_vel_p/_i/_d`）；
* `bool update(const float dt)` — 一次循环输出**推力设定**并填充 `attitude_setpoint`；
  文档注释明确说明推力设定也可由位置-速度 PID 环重算；
* `setThrustLimits(min, max)`、`setHorizontalThrustMargin(margin)` — **推力限幅与水平裕度**；
* `void _velocityControl(const float dt)` — 速度 PID 单独成函数。

**"推力矢量 → 姿态"由 `ControlMath` 承担**（`PositionControl/ControlMath.hpp`）：

| 函数 | 职责 |
|---|---|
| `thrustToAttitude(thr_sp, yaw_sp, att_sp)` | 由**期望 3D 推力矢量 + 偏航角**构造姿态设定 |
| `bodyzToAttitude(body_z, yaw_sp, att_sp)` | 由**期望机体 z 轴方向**（世界系）+ 偏航构造姿态设定 |
| `limitTilt(body_unit, world_unit, max_angle)` | **倾角限制**：把机体轴与参考轴的夹角限制在最大值内 |
| `constrainXY(v0, v1, max)` | 两个二维矢量和的上限约束，**v0 优先于 v1** |

**这两件事值得单独记下**：

1. **位置环不直接输出姿态角，而是输出一个"期望推力矢量"**，再由 `ControlMath` 反解姿态。
   这正是我们公式 **D-4**（`T·R_wb[:,2]`）的逆问题——把"想要的方向"变成"该是什么姿态"。
   我们 Phase 4 的位置环必然要做这一步，`thrustToAttitude` 是成熟参照。
2. `constrainXY` 的 **"v0 优先"语义**说明 PX4 把**优先级**当作一等设计概念。

### 2.2 姿态环 → 机体角速率设定

证据：`src/modules/mc_att_control/AttitudeControl/AttitudeControl.hpp`

* 文件头注释直接给出算法出处：**Brescianini, Hehn, D'Andrea (ETH IDSC), 2013**，
  即**基于四元数的非线性姿态控制**（非小角度线性化）；
* `Vector3f update(const Quatf &q) const` — 输入姿态估计，**输出机体角速率设定**；
* `setProportionalGain(gain3d, yaw_weight)` — **偏航权重**；
* `setRateLimit(rate_limit)` — 输出角速率硬限幅；
* `setAttitudeSetpoint(qd, yawspeed_setpoint, dt)`、`adaptAttitudeSetpoint(q_delta)`；
* **二阶参考模型**：`_q_ref`（被跟踪的参考姿态）、`_omega_command`、`_omega_correction`、
  `_omega_n{50}`（自然频率 rad/s）、`_kq = _omega_n²`；`propagateReferenceModel(...)`
  把阶跃设定"抹平"并**生成速率前馈**；`setRefModelFrequency`、`setFeedForwardGain`、
  `setFeedForwardLimit`。

**三个可直接借鉴的思想**：

| 思想 | 说明 |
|---|---|
| **四元数非线性姿态误差** | 不用欧拉角、不做小角度近似 → 无万向节锁风险（与我们的冻结约定一致） |
| **二阶参考模型 + 速率前馈** | 姿态设定不是直接阶跃进速率环，而是经二阶参考模型平滑，并输出前馈速率。**避免阶跃激励速率环** |
| **偏航权重 `yaw_weight`** | 见 §6：这是**控制器侧**处理"偏航权限不足"的手段 |

### 2.3 速率环 → 归一化力矩

证据：`src/lib/rate_control/rate_control.hpp`

* 文件头注释：`PID 3 axis angular rate / angular velocity control`；
* `setPidGains(P, I, D)`（逐轴 3 维）、`setIntegratorLimit(lim_int)`；
* `Vector3f update(rate, rate_sp, angular_accel, dt, landed)` →
  **返回 `[-1,1]` 归一化力矩矢量**（不是 N·m！）；
* `angular_accel` 作为独立输入 → D 项用**测量角加速度**而非对误差差分（避免微分冲击）；
* `landed` 布尔 → **落地时冻结积分**；
* `resetIntegral()` / `resetIntegral(axis)`；
* `getRateControlStatus(rate_ctrl_status_s &)` → **把控制器内部状态（含积分项）发布出去用于日志**；
* `_gain_ff` — 速率→力矩直接前馈（注释说明主要对直升机有意义）。

### 2.4 速率环 ← 分配器的**饱和回馈**（与我们 D-028 的对应物）

证据：`src/modules/mc_rate_control/MulticopterRateControl.cpp`

```text
// update saturation status from control allocation feedback
if (_control_allocator_status_sub.update(&control_allocator_status)) {
        for (i in 0..2) {
                if (control_allocator_status.unallocated_torque[i] >  FLT_EPSILON) saturation_positive(i) = true;
                else if (control_allocator_status.unallocated_torque[i] < -FLT_EPSILON) saturation_negative(i) = true;
        }
        // TODO: send the unallocated value directly for better anti-windup
        _rate_control.setSaturationStatus(saturation_positive, saturation_negative);
}
...
_rate_control.update(rates, _rates_setpoint, angular_accel, dt, _maybe_landed || _landed);
```

同一文件中还可见：

* `_output_lpf_yaw.update(torque_setpoint(2), ...)` — **偏航力矩被低通滤波**；
* `_rate_control.resetIntegral()` — 在特定条件下清积分；
* 发布 `vehicle_rates_setpoint`、`rate_ctrl_status`、`vehicle_thrust_setpoint`、`vehicle_torque_setpoint`。

> **这是本次调研最重要的发现之一。** 我们的 Phase 1 裁决 **AS-5 / D-028** 规定：
> "控制层收到 `AllocationFailure` 时禁止继续积分累积，且必须保留 **anti-windup 接口**"。
> PX4 用**完全相同的思想**实现：分配器发布 `control_allocator_status.unallocated_torque`
> （**未分配到的力矩**），速率控制器把它转成逐轴正/负饱和标志，用于抗积分饱和。
>
> 而且 **PX4 自己在代码里写了 TODO**："send the unallocated value directly for better
> anti-windup"——即他们认为**只传布尔标志是信息丢失**。我们的设计返回
> `alpha` 与 `achieved_wrench`（连续量），正好落在他们想去的方向上。

---

## 3. 模块职责：controller / allocator / motor

### 3.1 分配器：通用"控制分配"，而非四旋翼专用混控

证据：`src/lib/control_allocation/control_allocation/ControlAllocation.hpp`

* `virtual void allocate() = 0;` — **纯虚接口**，分配算法可插拔；
* 维度是 **6 轴 × N 执行机构**：`enum ControlAxis { ROLL, PITCH, YAW, THRUST_X, THRUST_Y, THRUST_Z }`；
* 核心数据成员：
  * `_effectiveness`（6×N **效能矩阵 B**）、`_actuator_trim`（**配平点**）、
    `_actuator_min/_max`、`_control_allocation_scale`（**分配时施加的缩放**）、
    `_prev_actuator_sp`、`_actuator_slew_rate_limit`；
  * `getAllocatedControl() = B · (actuator_sp − trim) ⊙ scale` — **回算"实际实现了多少控制"**；
* `setControlSetpoint(control_sp)` / `allocate()` / `getActuatorSetpoint()` — 三段式用法；
* `clipActuatorSetpoint()`、`normalizeActuatorSetpoint()`（归一化到 `[-1,+1]`）、
  `applySlewRateLimit(dt)`、`setHadActuatorFailure(bool)`、`_dropped_axes`；
* **NaN 作为"停转电机"哨兵**：`applyNanToActuators(bitmask)` 把执行机构置 `NAN`，
  `getAllocatedControl()` 里 `nanToZero()` 还原为物理推力。

### 3.2 伪逆分配（`ControlAllocationPseudoInverse`）

证据：`ControlAllocationPseudoInverse.cpp`

* `_actuator_sp = _actuator_trim + _mix * (_control_sp − _control_trim)` ——
  **在"相对配平点的增量"空间里做线性分配**，`_mix = geninv(B)`（伪逆）；
* `updateControlAllocationMatrixScale()` + `normalizeControlAllocationMatrix()`：
  把效能矩阵按列归一化，使得**控制器输出可以保持在归一化 `[-1,1]` 语义**，
  于是**同一套增益可跨机型**；
* `normalizeControlAllocationMatrix()` 把 `|mix| < 1e-3` 的元素**置零**（数值卫生）；
* `setHadActuatorFailure` 的注释说明：**电机失效后阻止归一化缩放改变**，
  以保持控制器增益的物理含义稳定；
* `dropDependentAxes(...)`：按**固定优先级** `{THRUST_Z, ROLL, PITCH, THRUST_X, THRUST_Y, YAW}`
  （注释：*highest priority first*）逐行做 Gram–Schmidt/Cholesky 独立性检验，
  独立性不足的行**整行置零**并记入 `_dropped_axes` 位掩码。

### 3.3 顺序去饱和（`ControlAllocationSequentialDesaturation`）

证据：`ControlAllocationSequentialDesaturation.hpp`（继承自伪逆分配）

* 文件说明：*"sequentially modifies control demands in order to eliminate the saturation of the actuator setpoint vector"*；
* `static constexpr float MINIMUM_YAW_MARGIN{0.15f}` — **保证偏航保留最小裕度**；
* `desaturateActuators(actuator_sp, desaturation_vector, increase_only)`：
  **沿给定方向"平移"输出**以解除饱和。注释给出的关键性质是：
  > 若 `desaturation_vector` 沿垂直推力轴，则"**通过平移垂直推力设定来最小化饱和，
  > 而不改变 roll/pitch/yaw 加速度**"。
* `computeDesaturationGain(...)` — 求出"解除最严重饱和所需的最小增益"；
* 注释**明确承认局限**：只沿给定轴平移，**极端情况下输出仍可能超出 `[min,max]`**；
* 三种策略（由参数 `MC_AIRMODE` 选择）：

| 策略 | 行为（原文要点） |
|---|---|
| `mixAirmodeRP()` | **airmode（roll/pitch）**：*thrust is increased/decreased as much as required to meet the demanded roll/pitch*；偏航**不允许**增大推力 |
| `mixAirmodeRPY()` | 全 airmode：同样由推力补偿，**但 roll/pitch 优先于 yaw** |
| `mixAirmodeDisabled()` | 无 airmode：**推力永不被增大**，改为**削减 roll/pitch/yaw**；推力可被减小以解除上界饱和 |
| `mixYaw()` | 偏航行为：上界允许**减小推力至多 15%** 以换取偏航权限；下界**永不增大推力**，改为削减偏航 |

> **这是本次调研最重要的发现之二，直接回答了我们 Phase 1 遗留的 P-2 问题。**
>
> 我们证明过（`mixer_model.md` §6.3.3 / 风险 R-7）：`n⁰_i < 0` 表示"某旋翼需反转"，
> **正比例缩放永远无法修复**，且我们推导出唯一可行方向是
> "**增大总推力**（爬升换取力矩裕度）或减小指令力矩"。
>
> **PX4 的 `mixAirmodeRP` 做的正是前者**：按需增大推力以兑现 roll/pitch 指令。
> 也就是说，我们的 `AllocationFailure(NEGATIVE_COMPONENT)` 在 PX4 里对应一个
> **有意的、有名字的降级策略（airmode）**，而不是失败。
>
> **这给出 N-8 后续的一条现成候选路径**（见 `controller_design_reference.md` §10）。

### 3.4 电机层（PX4）

PX4 的电机模型不在这四个 mc_* 模块里；`ControlAllocation` 的输出是**执行机构设定**
（归一化），再经执行机构驱动层映射到电调。`_effectiveness` 矩阵把
**电机转速平方→推力/力矩**的物理关系压缩成一个常量矩阵（配合 `_actuator_trim`
与线性化点），**因此 PX4 的电机模型是"线性化 + 配平"形式**，
与我们的 `T = k_T n`（`n = ω²` 严格二次）不同：他们把非线性吸收进效能矩阵的
工作点附近。

---

## 4. 参数管理方式

证据：`src/modules/mc_att_control/mc_att_control_params.yaml`（以及 `mc_rate_control_params.yaml`、
`multicopter_position_control_*.yaml`）

**声明式 + 富元数据**。每个参数是一个 YAML 记录：

```yaml
module_name: mc_att_control
parameters:
- group: Multicopter Attitude Control
  definitions:
    MC_ROLL_P:
      description:
        short: Roll P gain
        long:  Roll proportional gain, i.e. desired angular speed in rad/s for error 1 rad.
      type: float
      default: 4.0
      min: 0.0
      max: 12
      decimal: 2
      increment: 0.1
```

要点：

| 特征 | 证据 |
|---|---|
| **单位显式** | `MC_ROLLRATE_MAX` 带 `unit: deg/s` |
| **上下限与步长** | `min` / `max` / `increment` / `decimal` 齐全 |
| **物理意义写入参数** | `long` 字段解释量纲与用途（如 `MC_ROLL_P` 明说"误差 1 rad 对应 rad/s"） |
| **设计理由写入参数** | `MC_YAW_WEIGHT` 的 `long` 解释**为什么**要降低偏航优先级 |
| **分组** | `group:` 段；同一文件可声明**属于别组**的参数（`mc_att_control_params.yaml` 里出现 `MC_MAN_TILT_TAU` 属 "Multicopter Position Control"） |
| **代码侧注入** | C++ 用 `DEFINE_PARAMETERS((ParamFloat<px4::params::XXX>) _param_xxx, ...)` 绑定 |

> **与我们的参数体系对照**：我们用"**键名后缀携带单位**"（`_kg`, `_radps`, …）+
> 单一 YAML 源 + `null` 即硬错误。PX4 用"**独立 `unit` 字段**"+ 上下限。
> 两者可合并：我们的键后缀已经消灭单位歧义，但**缺少机器可读的上下限**，
> 而我们的 V1–V14 恰好是手写在装载器里的。**这是 §7 的一条可借鉴项。**

---

## 5. 状态估计与控制器接口

| 接口 | 载体 | 证据 |
|---|---|---|
| 估计 → 姿态环 | `vehicle_attitude`（姿态四元数） | `mc_att_control_main.cpp` 订阅 |
| 估计 → 速率环 | `vehicle_angular_velocity`（+ `angular_accel`） | `MulticopterRateControl.cpp` 订阅 |
| 估计 → 位置环 | `vehicle_local_position` | `MulticopterPositionControl.cpp` |
| **分配器 → 速率环（回馈）** | `control_allocator_status.unallocated_torque` | `MulticopterRateControl.cpp`（见 §2.4） |
| 控制器 → 日志 | `rate_ctrl_status`（含积分项等内部状态） | `getRateControlStatus(...)` |
| 无人值守/降落状态 | `vehicle_land_detected.maybe_landed` → 冻结积分 | `update(..., _maybe_landed || _landed)` |

**两个值得注意的约定**：

1. **NaN = "本轴无设定值/未提交"**。`ControlMath` 提供 `addIfNotNan`、
   `addIfNotNanVector3f`、`setZeroIfNanVector3f`，用于支持"位置/速度/加速度设定值的
   任意组合"（未提交的维度用 NaN 表示）。
   → 这与我们"**`null` 即硬错误**"的做法**取向相反**：他们用 NaN 表达"无所谓"，
   我们要求"必须显式"。注意二者语义域不同（他们是**运行期设定值**，我们是**配置参数**），
   但**同一种"用 NaN 表达缺席"的习惯若渗入参数层，会直接违反我们的 V1/V3**。
2. **控制器内部状态是可观测的**（`getRateControlStatus` → 话题 → 日志）。
   这对调参与**验证抗积分饱和行为**是必需的。

---

## 6. 偏航权限：控制器侧 vs 分配器侧

PX4 在**控制器侧**预先避免偏航饱和：`MC_YAW_WEIGHT`（默认 `0.4`，范围 `[0,1]`），
其 `long` 说明写得很直白：

> *"Deprioritizing yaw is necessary because multicopters have much less control authority
> in yaw compared to the other axes and it makes sense because yaw is not critical for
> stable hovering or 3D navigation."*

并且分配器侧还有 `MINIMUM_YAW_MARGIN = 0.15` 做兜底。

> **对我们的直接启示**：我们在 `mixer_model.md` §6.4 证明过——偏航力矩需求增大时，
> `n⁰` 的某些分量会先变成负值，于是触发 `AllocationFailure(NEGATIVE_COMPONENT)`。
> PX4 的应对是**在控制器里就把偏航需求压低**，使其根本不进入不可实现区。
> 即：**PX4 预防，我们检测**。两者不冲突，**建议 Phase 3 的姿态/速率环引入偏航权重**，
> 从源头减少 `AllocationFailure` 的发生率（详见 `controller_design_reference.md` §7 A-06）。

---

## 7. 哪些设计适合 QuadControl Lab

| 编号 | 设计 | 采纳方式 | 对应我们的冻结约定 |
|---|---|---|---|
| **A-01** | **分配器 → 控制器的饱和回馈**（`unallocated_torque` → anti-windup） | Phase 3 实现速率环时，按我们 D-028 的 `allocation_ok` 语义落地，并**采用 PX4 自己 TODO 里想去的方向**：传连续量而非仅布尔 | D-028 / AS-5 |
| **A-02** | **四元数非线性姿态控制 + 二阶参考模型 + 速率前馈** | Phase 3 姿态环的首选结构；参考模型把阶跃抹平并生成前馈 | 我们的 C-9/C-19、S-4 已就绪 |
| **A-03** | **控制器内部状态可观测** | 控制器暴露内部状态（积分项、饱和标志）以供记录与验证 | 支撑我们的 S-37（待实现） |
| **A-04** | **推力矢量 ↔ 姿态的显式互解（`thrustToAttitude` / `limitTilt`）** | Phase 4 位置环实现时采用；倾角限制是安全必需 | 公式 D-4 的逆问题 |
| **A-05** | **参数元数据：`unit` / `min` / `max` / `increment` / 设计理由** | 在 `quad_params.yaml` 引入机器可读的上下限，使 V 规则从"代码里手写"变成"数据驱动" | 我们的 V1–V14 可据此自动化 |
| **A-06** | **偏航权重**（`MC_YAW_WEIGHT`） | Phase 3 引入，从源头降低偏航饱和概率 | 直接缓解 `mixer_model.md` §6.4 的 P-2 |
| **A-07** | **优先级作为显式概念**（`constrainXY` 的 v0 优先、`dropDependentAxes` 的轴优先级） | 记录为 SA-3 之外的设计空间；用于未来多执行机构场景 | 与 `mixer_model.md` §6.3 SA-2 候选呼应 |
| **A-08** | **掉落不可独立实现的轴并记录**（`_dropped_axes` 位掩码） | 概念可用：**但我们必须同时报告，绝不静默** | 见 §8 N-01 |

---

## 8. 哪些设计**不**采用（及原因）

| 编号 | 不采用 | 原因 |
|---|---|---|
| **N-01** | **clip 作为饱和策略**（`clipActuatorSetpoint`、`normalizeActuatorSetpoint` 后截断） | **直接违反我们冻结的 FP-2 / FB-1**。截断后的结果**不在 `{α w}` 射线上**，`achieved_wrench` 与 `requested_wrench` 连方向都不同，会让日志无法如实描述飞行器实际做了什么（裁决 AS-4 / D-024） |
| **N-02** | **NaN 作为控制流哨兵**（停转电机、未提交设定值） | 我们的纪律是**显式状态 + 硬错误**。NaN 在数值上会**静默传播**，正是 V1/V3 要消灭的失败模式 |
| **N-03** | **通过 uORB 在控制环之间异步通信** | 与 `forbid_wall_clock: true` 的确定性定步长要求冲突。我们要求"同一步长内所有模块用同一个状态、同一个 `dt`"（`architecture.md` F6） |
| **N-04** | **效能矩阵的"配平点 + 线性化 + 归一化缩放"整层** | 概念先进（跨机型复用增益），但引入一整套归一化语义；我们 Phase 2 已冻结**物理量接口**（`T` 用 N、`τ` 用 N·m、`n = ω²`）。**暂不引入**，若未来支持多机型再评估 |
| **N-05** | **"不可实现就静默轴降级"**（`dropDependentAxes` 直接整行置零） | 我们**必须显式报告**（AS-4）。可以借用"如何检测轴线性相关"的**数学**（Gram–Schmidt/Cholesky），但**输出必须是失败报告或带报告的降级**，不能是无声置零 |
| **N-06** | **6 轴分配（含 `THRUST_X/Y`）与倾斜旋翼支持** | 我们的机架冻结为 **X 型、4 旋翼、`layout: "X"`（CF-1/D-013）**，水平推力分量恒为零。引入 6 轴会破坏公式 X-7 的冻结矩阵 |
| **N-07** | **执行机构失效处理（`setHadActuatorFailure`、失效后轴掉落）** | 超出 v1 范围（`assumption.md` A-11 无故障建模）。**记录为未来扩展**，不在 Phase 3 |
| **N-08** | **执行机构变化率限幅（slew rate）** | 会引入**新的执行机构状态**，而我们的状态被冻结为 **13 维且不含旋翼状态**（CF-5 / D-014）。引入即为破坏性变更 |
| **N-09** | **增益压缩 / 自适应（`GainCompression`，基于 Orr & Van Zwieten 谱阻尼器）** | 属自适应控制，需要振荡检测器与新状态，且该实现的参数在本版本中挂在固定翼组（`FW_GC_EN`）。**明确超出 Phase 3** |
| **N-10** | **偏航力矩低通滤波**（`_output_lpf_yaw`） | 引入**控制器内部滤波器状态**与相位滞后；我们尚无噪声模型（A-12 理想状态反馈），现在引入是无目标的复杂度。**记录待 Phase 5/6** |

---

## 9. 证据局限（诚实声明）

1. 本分析只覆盖 §0 清单中的 **~30 个 PX4 文件**，不是全仓库审计。未读文件中的设计与
   本文结论无关，但也**可能改变局部判断**（例如 `ActuatorEffectivenessMultirotor` 的具体
   效能矩阵构造，本文只依据其接口推断"由几何与系数组装"）。
2. 本文对"电机层"的描述基于 `ControlAllocation` 的接口与 `_effectiveness` 语义，
   **未通读电机/电调驱动实现**，因此"PX4 电机模型是线性化+配平形式"是**接口层面的结论**，
   不等于 PX4 内部不存在严格二次模型。
3. 所有引用的行为均来自 commit `c4e4ef98e9d7` 的快照；上游可能已变更。
   引用时请连同该 SHA 一起引用。
