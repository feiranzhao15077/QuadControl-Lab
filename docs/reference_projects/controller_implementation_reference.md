# 开源飞控控制器**实现**参考分析 (Open-Source Controller Implementation Reference)

> **状态: 调研分析（Phase 3B-3b-0）— 待负责人评审**
> 文档版本: `0.1.0` ｜ 阶段: **Phase 3B-3b-0 — 控制器工程实现调研**
> 基线: `HEAD = 3159d72`（Phase 3B-3a 裁决同步完成）
> 上游依据: [`controller_design_reference.md`](controller_design_reference.md)（Phase 2.5 综合结论）·
> [`PX4_control_architecture.md`](PX4_control_architecture.md) · [`Crazyflie_control_architecture.md`](Crazyflie_control_architecture.md) ·
> [`../control/rate_controller_design.md`](../control/rate_controller_design.md)（Phase 3B-1，FROZEN）·
> [`../control/attitude_controller_design.md`](../control/attitude_controller_design.md)（Phase 3B-2，FROZEN）·
> [`../control/phase3b3a_decisions.md`](../control/phase3b3a_decisions.md)（D-045…D-051）
>
> **本文件性质**：**工程实现层面**的对照分析，**不复制任何上游代码**，**不引入任何第三方依赖**。
> 本阶段**只产出文档**：`core/**`、`controllers/**`、`configs/**`、`simulation/**`、`experiments/**`
> **零改动**，`controllers/**/*.py` 仍为 **0**。
>
> **⚠️ 证据强度分级（阅读前必读）**：本文件的结论按证据强度分三级，**逐条标注**：
>
> | 标记 | 含义 | 可用于 |
> |---|---|---|
> | **【P】** 钉住 | 来自本仓库 Phase 2.5 已钉住 commit 的既有分析（PX4 `c4e4ef98e9d7`、Crazyflie `535ae54ce622`），含文件+符号级证据 | 直接作为实现依据 |
> | **【S】** 检索 | 来自本次调研的**公开二手材料**（官方 Wiki、公开代码托管页面、第三方技术文档），**本次环境无法拉取上游源码核对**（见 §7） | 作为**设计取向**参考，**不得**作为逐行实现依据 |
> | **【G】** 通识 | 该领域**公知的架构事实**（如"ArduPilot 是级联控制"），未逐行核对 | 仅用于建立对比框架 |

---

## 1. 开源飞控控制器架构概览

### 1.1 总表

| 项目 | 控制层级 | 姿态表示 | rate 控制 | attitude 控制 | 积分处理 | 饱和处理 |
|---|---|---|---|---|---|---|
| **PX4**【P】 | `mc_pos_control` → `mc_att_control` → `mc_rate_control` → `control_allocation`（**四个独立模块 + uORB 话题**） | 四元数（`vehicle_attitude`），**无非线性→欧拉角往返** | `lib/rate_control` 的 3 轴 PID，输入 `(rate, rate_sp, angular_accel, dt, landed)`，输出 **`[-1,1]` 归一化力矩** | 四元数**非线性**控制（Brescianini/Hehn/D'Andrea 2013）+ **二阶参考模型**（`_omega_n = 50 rad/s`） | 有积分项；`setIntegratorLimit`；**`landed` 冻结**；`resetIntegral()`；`setSaturationStatus`（来自分配器回馈） | 分配器**送回** `unallocated_torque` → 逐轴正/负饱和标志 → 抗积分饱和；分配器另有 clip / airmode / 顺序去饱和三种策略 |
| **Crazyflie**【P】 | `positionController` → `attitudeControllerCorrectAttitudePID` → `attitudeControllerCorrectRatePID` → `powerDistribution*`（**同一固定任务内的显式顺序**） | **欧拉角**（`attitude_t` 的 roll/pitch/yaw），速率环吃**原始陀螺** | 3 轴 PID，输出 `control_t` 的 `roll/pitch/yaw`（执行机构级，`int16`） | 欧拉角 PID：`actual rpy` vs `desired rpy` → 期望角速率 | 速率环 PID 内**误差积分**；一阶低通滤波 + 积分限幅；速率环数据源为陀螺 | `powerDistribution` 三分支：legacy 和差混控 / `forceTorque`（物理量）/ `force`；`powerDistributionCap` 用**加法平移**（全电机同减）而非比例缩放，且**返回是否限幅** |
| **Betaflight**【S】 | 单一 **PID 循环**（`pid.c`），姿态设定 → 速率误差 → 电机混控，**级联压缩在一处** | **欧拉角设定 + 机体角速率**（不做四元数外环） | 单环 PID（设定为角速率），P/I/D **逐轴 + 可带 feedforward** | 只有"设定值整形 + 角度/速率模式切换"，**没有独立的四元数姿态环** | 积分项**逐轴独立** + **`itermLimit` 输出侧限幅** + **`itermRelax`（按设定值/油门松脱）** | `PIDSUM_LIMIT`、`motorLimit`、混控后**按比例缩放**；另有 dterm 滤波与 gyro 限幅 |
| **ArduPilot**【G】 | `AC_AttitudeControl` → `AC_AttitudeControl_Sub`（姿态）→ `AP_Motors`（分配）+ 电机库 | 四元数（`AC_AttitudeControl` 家族提供四元数/欧拉角两种接口，四旋翼走四元数） | 姿态环内的角速率 PID（`rate_controller_run`） | 级联：角度/角速率设定 → `sqrt_controller`（**输入整形**）→ 角速率参考 | 姿态环 PID 有 I 项 + 积分限幅；速率环 PD + 前馈为主 | 推力矢量/力矩**同时受限**：`ATC_THR_MIX_*` 系列的推力-力矩权衡 + `AP_Motors` 的混控缩放 |

### 1.2 三种"控制器 ↔ 分配器"耦合方式（本表是后续所有对比的基础）

| 模式 | 项目 | 控制器输出 | 分配器是否回馈 |
|---|---|---|---|
| **A. 物理量 + 独立分配 + 回馈** | **PX4** | 归一化力矩设定 | ✅ **有**（`unallocated_torque` → saturation status） |
| **B. 物理量/归一化 + 同文件分配 + 无回馈** | Crazyflie | `control_t`（含 `controlMode` 声明） | ⚠️ 部分（`powerDistributionCap` **返回是否限幅**，但控制器**不使用**它做 anti-windup） |
| **C. 单环内联混控** | Betaflight | 电机混控值（PWM/DShot） | ❌ 无（限幅在混控后按比例缩放，信息不回传） |
| **D. 级联 + 独立电机库** | ArduPilot | 姿态/速率设定 + 推力 | ⚠️ 分配层做推力-力矩权衡，回馈不构成显式 anti-windup 接口 |

> **本项目位于 A 类，且走得更远**：我们有 **`AllocationFeedback`**（六字段，D-034），
> 把 `alpha`、`achieved_wrench`、`failure_reason` 都送回速率环。
> §4 的差异矩阵会说明这相对于四者的确切位置。

---

## 2. Rate Controller 分析

### 2.1 PX4（`lib/rate_control` + `mc_rate_control`）【P】

**数学形式**（据 `rate_control.hpp` 接口与文件头注释 `PID 3 axis angular rate control`）

```
u_axis = Kp·e_ω + Ki·∫e_ω dt + Kd·ω̇_meas        （输出归一化到 [-1, 1]）
e_ω    = ω_sp − ω
```
* **D 项输入是 `angular_accel`（独立输入）**，不是对误差做差分；
* 有 `_gain_ff`（速率→力矩直接前馈），注释说明主要对直升机有意义。

**软件接口**（证据：`src/lib/rate_control/rate_control.hpp`）

| 接口 | 作用 |
|---|---|
| `setPidGains(P, I, D)` | 逐轴 3 维增益 |
| `setIntegratorLimit(lim_int)` | 积分限幅 |
| `update(rate, rate_sp, angular_accel, dt, landed)` | **一次更新，返回 `[-1,1]` 力矩** |
| `setSaturationStatus(pos, neg)` | **接收分配器回馈**（见 §4.2） |
| `resetIntegral()` / `resetIntegral(axis)` | 显式复位 |
| `getRateControlStatus(status&)` | **把内部状态（含积分项）发布出去用于日志** |

**状态变量**：三轴积分项、饱和标志（正/负）、最近一次输入（供状态发布）。

**优点**
1. **D 项用测量角加速度**，从接口上消灭微分冲击（我们的 RC-U9 采用同一取向）；
2. **饱和状态是逐轴有符号的**（`saturation_positive/negative`），比单一布尔信息多；
3. **内部状态可观测**（`getRateControlStatus`），使抗饱和行为**可被验证**；
4. `landed` 作为一个**显式语义输入**（落地即冻结积分），把"工况"变成接口的一部分。

**缺点 / 与本项目的张力**
1. **输出归一化 `[-1,1]`**：与我们冻结的**物理量接口**（N / N·m，D-022）不兼容（`architecture.md` N-04 已拒绝该层）；
2. **饱和回馈只用布尔**——PX4 自己在代码里留了 TODO：*"send the unallocated value directly for better anti-windup"*，即他们**自己承认这是信息丢失**；我们的 `AllocationFeedback` 正是那个方向；
3. **积分复位条件分散**（`landed`、`resetIntegral()` 调用点）⇒ 复位时机不易从接口层穷举；我们要求**门控（冻结）而非复位（清零）**（D-034 / RC-AW4），语义更单一。

### 2.2 Crazyflie（`controller_pid.c` + `attitude_controller.h`）【P】

**数学形式**（速率环）

```
actuator_out = Kp_r·e_ω + Ki_r·∫e_ω dt + Kd_r·de_ω/dt      （逐轴，int16 执行机构级）
```
* 速率环**直接吃原始陀螺** `sensors->gyro`（`-sensors->gyro.y` 处有符号补丁），
  刻意绕开估计器延迟——这是**有意的接口设计**（`controller_design_reference.md` A-22）；
* 姿态环与速率环**同属一个接口文件**，被视为"一个控制器的两段"。

**优点**
1. **极简**：一个文件读完整个级联，适合作为"最小可运行形态"的参照；
2. **数据源分离**：外环用估计状态、内环用原始陀螺，接口上就体现了带宽差异；
3. `powerDistributionCap` 是**唯一在四者中返回"是否发生限幅"**的分配实现——虽未被控制器消费，
   但说明"把限幅事实暴露出来"是自然需求。

**缺点（对本项目而言多为反例）**
1. **欧拉角贯穿姿态环**（`attitude_t roll/pitch/yaw`，`capAngle` 归一化）⇒ 有万向节锁与
   角度回绕问题，与我们的 N-16/N-28 直接冲突；
2. **符号补丁**（`-gyro.y`、`control->yaw = -control->yaw`）⇒ 与 N-26 冲突；
3. **限幅是加法平移 + 逐电机截断**（`capMinThrust`），负推力直接截 0 ⇒ 与 FB-1/FB-2 冲突；
4. **控制器输出不是物理力矩**（`int16` 执行机构级）⇒ 与 F3/D-022 冲突。

### 2.3 Betaflight（`src/main/flight/pid.c`）【S】

> **证据强度声明**：Betaflight **不在** Phase 2.5 的钉住清单内。本节基于公开二手材料
> （见 §7.2 的来源与局限），**只做设计取向层面的归纳**，**不引用具体变量名作为实现依据**，
> 也**不给出** commit 级引用。任何要落地的借鉴项必须按 §6.5 的流程先自行复核。

**数学形式（取向）**

```
axis_out = P·e + I·∫e + D·de/dt + FF·(setpoint 导数项)      （逐轴，单环）
e        = setpoint_rate − gyro_rate      （设定值可含 expo/角度模式换算）
```

**四个值得记录的工程处理（这是 Betaflight 的真正价值所在）**

| 机制 | 作用 | 与本项目的关系 |
|---|---|---|
| **积分输出侧限幅**（积分项对总输出的贡献被限幅，而不只是积分状态被限幅） | 直接限制"积分能把输出推多远"，比单纯限 `∫e` 更贴近"输出权限" | ⚠️ **部分可借鉴，但必须重新论证**：我们的 `ξ_max`（RC-I7）限的是**状态**；输出侧积分限幅是另一种机制。见 §4.4 |
| **积分松脱 / 条件积分**（在设定值快速变化或油门突变时抑制积分累积） | 抑制"设定值阶跃 → 积分冲击"，属**前馈式**防饱和 | ✅ **思想可用**：我们的条件积分已由 `AllocationFeedback` 门控；本例是"由设定值变化率门控"的**附加**判据（§6.1 建议以可关闭形式记录） |
| **D 项独立滤波**（陀螺与 D 项各自滤波，含静态陷波） | 抑制 D 项噪声放大 | ❌ **不引入**：A-12 理想状态反馈下无噪声目标；引入滤波器会生成**新的控制器内部状态**（`controller_design_reference.md` N-10 同类理由） |
| **硬实时单循环结构**（一次循环内完成 设定值→PID→混控→输出） | 延迟最小、抖动可控 | ⚠️ **结构可用、实现不可用**：我们的 `forbid_wall_clock` 与"显式顺序 + `step_index`"（Crazyflie 式）比"尽力而为的硬实时循环"更可复现 |

**缺点（明确禁止采用）**
1. **rate expo / 设定值曲线**：把非线性塞进设定值通道，使"控制器传递函数"不再是单一数学对象（§5 禁止项）；
2. **混控后按比例缩放且不回馈**：`achieved` 信息丢失（我们的 SA-3 已把缩放因子 `alpha` 变成**输出字段**）；
3. **PWM/DShot 作为控制器输出**：与 D-022 的 `n = ω²` 物理量链冲突；
4. **积分"松脱"判据依赖油门/设定值历史**：属于隐藏状态耦合，难以用单一断言验证。

### 2.4 ArduPilot（`AC_AttitudeControl` / `AC_AttitudeControl_Sub` / `AP_Motors`）【G】

**架构取向**
* 姿态环 = **级联**：外环（角度或角速率设定）→ 内环（角速率 PID）；
* 四旋翼路径走**四元数**姿态接口；
* 内环 PID 以 **PD + 前馈**为主，I 项主要用于**稳态配平**而非带宽塑形；
* 输出经 `AP_Motors` 库映射到电机，**该库同时承担"力矩缩放"与"推力/力矩权衡"**。

**可借鉴的工程取向**
1. **速率参考的输入整形**：外环输出不是"直接用误差乘增益"，而是经过整形器 → 生成**受约束的角速率参考**。这给速率环一个**物理可实现的设定值**，与我们的
   "姿态环输出 `ω_ref` + 参考模型"（AT-C3）方向一致；
2. **推力-力矩权衡是显式配置**（不是硬编码策略）：饱和时"牺牲多少推力换力矩"是一个参数化的、可审计的选择；
3. **参数按功能分组**（`ATC_*`），与我们的 `control.rate` / `control.attitude` 分组同构。

**缺点 / 不可借鉴处**
1. **推力-力矩权衡发生在分配层**：与 D-033"前馈/补偿只在 controller 侧"冲突——
   我们的分配器**只**能报告 `AllocationFailure`，**不得**自行改 `w`（FB-4）；
2. **多机型通用性带来的抽象层**（多旋翼/直升机/固定翼共用框架）：我们不追求跨机型，
   引入该抽象只会增加验证面。

---

## 3. Attitude Controller 分析

### 3.1 四者的姿态环形态

| 项目 | 姿态误差 | 最短路径 | `ω_ref` 生成 | 级联关系 |
|---|---|---|---|---|
| **PX4**【P】 | **四元数非线性误差**（Brescianini 等 2013），不经过欧拉角 | 由四元数误差定义隐含处理（同一旋转的两个符号等价） | `update(q)` 直接输出机体角速率设定；**二阶参考模型** `_q_ref`/`_omega_command` 生成前馈与平滑参考 | 姿态环 → `vehicle_rates_setpoint` → 速率环（**独立模块**） |
| **Crazyflie**【P】 | **欧拉角差** `desired rpy − actual rpy`，含 `capAngle` 回绕处理 | 靠 `capAngle` 把角度归一化到 `(-π, π]`，**本质是角度回绕补丁**，不是四元数最短路径 | 姿态 PID 直接输出 `rateDesired` | 同一文件内的两段调用（**非独立模块**） |
| **Betaflight**【S】 | **欧拉角设定 + 角速率模式**，无独立姿态环 | 不适用（角度模式由设定值通道处理，含回绕逻辑） | 角度模式下由角度误差产生速率设定；**本质仍是单环 + 设定值换算** | 级联被压缩进单一 PID 循环 |
| **ArduPilot**【G】 | 四元数（`AC_AttitudeControl` 家族）；也提供欧拉角接口 | 由四元数误差实现 | `input_*` → `sqrt_controller` 整形 → 角速率参考 | 姿态环 → 角速率参考 → `rate_controller_run`（同族内） |

### 3.2 在本项目视角下，这四种做法的确切位置

我们的 Phase 3B-2 **已冻结**（D-041 / AT-E1…AT-E3 / AT-S1…AT-S4）：

```
q_e   = q_wb* ⊗ q_ref_wb            （AT-E1，b → b_ref）
e_att = 2·vec(q_e)                  （AT-E3）
q_e ← −q_e  当 q_e,w < 0            （AT-S1/S2，最短路径）
q_e,w = 0 时用确定性 tie-break        （AT-S3'）
ω_cmd = Kp_att ⊙ e_att + ω_ref_ff   （AT-C3）
```

对照结论：

| 维度 | 本项目 | 与四者的关系 |
|---|---|---|
| 姿态表示 | **四元数**（唯一） | 与 PX4、ArduPilot 同向；与 Crazyflie（欧拉角）、Betaflight（欧拉角设定）**冲突** |
| 最短路径 | **显式冻结**（`q_e,w < 0` 取反 + 180° 确定性 tie-break） | PX4 未把该分支变成**文档化的确定性规则**；Crazyflie 用 `capAngle` 解决**角度**回绕（不同问题）；我们把它提升为可断言条款（R2-V-03） |
| `ω_ref` 生成 | `Kp_att ⊙ e_att + ω_ref_ff`，**无积分、无 D 项**（D-036 / AT-21） | PX4 同结构（P + 前馈）且额外带参考模型；ArduPilot 带输入整形；我们暂不引入参考模型（`P3B2-O-3`） |
| 级联关系 | 两环**分属两个包、两个冻结接口**（N-29 / AC-1） | 与 PX4、ArduPilot 同向；与 Crazyflie（同文件两段）、Betaflight（单环）**冲突** |
| 偏航处理 | 偏航权重尚未引入（`controller_design_reference.md` A-06 建议项） | PX4 有 `MC_YAW_WEIGHT`；我们登记为后续可引入项（**不在本阶段**） |

**§3 的关键结论**：**姿态环的"数学形态"我们已经比四者都更严格地冻结了**；
四者能提供的是**工程实现经验**（状态可观测性、参考整形、饱和回馈），
而**不是**数学形态上的新信息。

---

## 4. Anti-windup 与饱和处理分析

### 4.1 四者 + 本项目的机制对比

| 项目 | 触发信号 | 机制 | 粒度 | 是否"清零" | 是否暴露给日志 |
|---|---|---|---|---|---|
| **PX4**【P】 | 分配器回馈 `unallocated_torque` → 逐轴正/负饱和标志；`landed` | **冻结积分累积**（抗积分饱和）+ 显式 `resetIntegral()` | 逐轴**有符号**（正/负分别置位） | 饱和时**冻结**；特定条件下**清零** | ✅ `rate_ctrl_status` 含积分项 |
| **Crazyflie**【P】 | 自身输出限幅（`capMinThrust`）；`thrust == 0` 时把 roll/pitch/yaw 一并清零 | 积分限幅 + **推力为零即清零姿态输出** | 整体 | **是**（清零） | ⚠️ 有限（`LOG_ADD` 暴露 `attitudeDesired`/`rateDesired`） |
| **Betaflight**【S】 | 自身 `pidSum` 限幅；设定值变化率（积分松脱） | 积分**输出侧**限幅 + 条件积分 + 混控后比例缩放 | 逐轴 | 部分（松脱 = 抑制而非清零） | ⚠️ 通过黑盒日志 |
| **ArduPilot**【G】 | 输出限幅 + 推力/力矩权衡 | 积分限幅 + 分配层推力-力矩权衡 | 逐轴 + 矢量 | 部分 | ⚠️ 通过日志话题 |
| **本项目（FROZEN）** | **`AllocationFeedback`**（`allocation_ok` + `alpha`，D-034） | **门控 `g`**（RC-AW1）：`g = 1 ⟺ ok ∧ α ≥ 1−ε_α`；**冻结不清零**（RC-AW4） | **整向量标量**（RC-I6，v1 明确不做逐轴） | **永不自动清零**（RC-I5：仅显式复位，且禁止运行中自动复位） | ✅ **强制**（A-03 / RC-I4：`ξ`、`g`、`α`、饱和标志必须可取出） |

### 4.2 PX4 的饱和回馈（本项目最重要的对照物）【P】

原文（`MulticopterRateControl.cpp`，Phase 2.5 引用）：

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
```

**三点分析**：

1. **方向与我们一致**：分配器把"没兑现多少"送回控制器，控制器据此抑制积分。
   这正是我们的 `AllocationFeedback`（D-034）。
2. **它在阈值化之前是连续量**：`unallocated_torque` 是逐轴连续力矩差，
   被**人为阈值化**成布尔。TODO 说明上游自己认为这是**信息损失**。
   我们的设计**不做这一步损失**：直接送 `alpha` 与 `achieved_wrench`（AC-14）。
3. **它有符号、我们有幅度**：PX4 的两布尔给出"哪一侧饱和"；我们给出"缩放到多少"。
   两者**信息维度不同、可互补**——但我们的语义已足以覆盖（`α<1` 即部分兑现，
   `ok=False` 即完全未兑现），因此**不追加有符号布尔**（避免两套饱和语义）。

### 4.3 Betaflight 的积分管理（工程经验的来源）【S】

值得记录的三个工程动作（**取向级**）：

| 动作 | 解决的问题 | 我们的对应/取舍 |
|---|---|---|
| 积分**输出侧**限幅 | 限制"积分能把输出推多远" | ⚠️ 我们限的是积分**状态**（`ξ_max`，CH-4）。二者不等价：状态限幅在增益大时允许更大的输出贡献。**记为待评估项**（§6.1 `R3B-O-3`） |
| **积分松脱**（设定值快速变化时抑制积分） | 设定值阶跃引起的积分冲击 | ✅ **思想已覆盖**：我们由 `AllocationFeedback` 门控；此处是**另一个**触发源（设定值变化率）。登记为可选附加判据（`R3B-O-4`，默认关闭） |
| D 项独立滤波 | D 噪声 | ❌ 不引入（A-12 无噪声；N-10 同类理由） |

### 4.4 差异矩阵（本项目 vs 四者）

| 维度 | PX4【P】 | Crazyflie【P】 | Betaflight【S】 | ArduPilot【G】 | **本项目（FROZEN）** |
|---|---|---|---|---|---|
| **触发信号来源** | 分配器回馈（**外部**） | 自身输出限幅（**内部**） | 自身 pidSum（**内部**） | 输出限幅 + 权衡（**内部**） | **分配器回馈**（`AllocationFeedback`，**外部 + 结构化**） |
| **信号类型** | 逐轴 bool ×2 | 标量（是否限幅，**未使用**） | 逐轴数值（内部） | 逐轴数值（内部） | **连续量**（`alpha`）**+ 结构体**（六字段） |
| **门控粒度** | 逐轴 | 整体 | 逐轴 | 逐轴/矢量 | **整向量**（v1；逐轴= `P3B1-O-2`） |
| **失败 vs 饱和** | 不区分（统一为 saturation status） | 不区分 | 不区分 | 部分区分（权衡） | **区分**：`AllocationFailure`（三枚举，含原因）vs `alpha<1`（部分兑现） |
| **积分处置** | 冻结 + 可复位 | 限幅 + 清零 | 输出侧限幅 + 松脱 | 限幅 | **冻结、永不清零、不衰减**（RC-AW4），仅**显式**复位（RC-I5） |
| **可观测性** | 状态发布 | 有限 | 有限 | 日志 | **强制**（RC-I4 / AC-21） |
| **失败事件记录** | 无（无失败概念） | 无 | 无 | 无 | **四字段必录**（`requested_wrench` / `raw allocation` / `failure_reason` / `timestamp`，D-028） |
| **禁止清单** | 无（clip 合法） | 无 | 无 | 无 | **FB-1…FB-4 / NF-1…NF-3**（禁 clip、禁静默降级、禁自动终止） |

**矩阵结论（一句话）**：**四者都把"饱和"当作一个需要就地处理的工程现象；
本项目把"饱和"当作一个需要被完整报告、可验证、且禁止被静默修复的契约。**
差异不在算法优劣，而在**契约强度**——这来自 D-024/D-028 的裁决，**不因调研而改变**。

---

## 5. 与 QuadControl-Lab v2 冻结架构对比

### 5.1 强制对照表（指令要求）

| 项目 | 开源实现 | 本项目 |
|---|---|---|
| **姿态表示** | PX4：四元数非线性；Crazyflie：欧拉角；Betaflight：欧拉角设定 + 角速率；ArduPilot：四元数（兼欧拉角接口） | **四元数**（`q_wb` 标量优先，Hamilton）；误差 `q_e = q_wb* ⊗ q_ref_wb`；**最短路径 + 180° 确定性 tie-break**；**禁止欧拉角进入控制内部**（N-16/N-28 / AT-9） |
| **rate 控制** | PX4：3 轴 PID → **归一化力矩**，D 用测量角加速度，有积分限幅；Crazyflie：3 轴 PID → `int16` 执行机构级；Betaflight：单环 PID → 混控值；ArduPilot：姿态环内角速率 PID + 分配层权衡 | **参考角加速度形式**（RC-U4'）：`u = Kp⊙e_ω + Ki⊙ξ − Kd⊙ω̇_meas` → `τ = I·u + ω×(Iω)`；**物理量输出**（N·m）；D 用实测角加速度差分（RC-U9）；**积分唯一存在于本环**（D-036） |
| **attitude 控制** | PX4：四元数 P + 二阶参考模型；Crazyflie：欧拉角 PID；Betaflight：无独立姿态环；ArduPilot：四元数 + 输入整形 | **无积分姿态环**（D-036）：`ω_ref = Kp_att ⊙ e_att + ω_ref_ff`；**无 D 项**（AT-21：阻尼由速率环提供，避免双重阻尼）；参考模型**暂不引入**（`P3B2-O-3`） |
| **参数管理** | PX4：YAML 声明 + `unit`/`min`/`max`/`increment` + 设计理由；Crazyflie：C 全局变量 + 地面站覆盖 + 编译宏（**三来源**）；Betaflight/ArduPilot：参数表 + 地面站 | **单一 YAML 源 + 键名单位后缀 + `null` 即硬错误**；`control` 组**类型化**、**冻结键集**、未知键**拒绝**（D-045）；**控制增益写入 `quad_params.yaml` 而非 `simulation_params.yaml`**（AC-37 / D-047）；**禁硬编码**（RC-P3 / AT-42） |
| **mixer 接口** | PX4：`ControlAllocation` 6×N 可插拔，输出执行机构设定；Crazyflie：`powerDistribution*` + `controlMode`；Betaflight：内联混控；ArduPilot：`AP_Motors` 库 | **闭式解析逆** `n = A⁻¹w`（X-12）；输出 **`n = ω²`**（D-022，非 `ω`、非归一化油门）；**控制器只输出 `Wrench`**（F2/F3）；分配器**只做分配**，禁实现任何控制补偿（D-033） |
| **saturation** | PX4：SA 型全局缩放 **+ clip + airmode + 顺序去饱和**（四种策略）；Crazyflie：加法平移 + 逐电机截断；Betaflight：混控后比例缩放；ArduPilot：推力-力矩权衡 | **SA-3 全局缩放**（唯一策略，D-021）；不可修复时返回 **`AllocationFailure`**（三枚举）；**禁止 clip**（FB-1）；**记录 `alpha` 与 `violation_index`**（不可省略，防降幅被误当原始输出） |
| **anti-windup** | PX4：分配器饱和回馈 → **逐轴布尔**，冻结 + 复位；Crazyflie：积分限幅 + 清零；Betaflight：**输出侧**限幅 + 积分松脱；ArduPilot：积分限幅 | **`AllocationFeedback` 六字段**（D-034）：`ok` + **连续** `alpha` + `requested`/`achieved` + `failure_reason` + `step_index`；**门控 `g`**、**冻结不清零**（RC-AW4）、**禁固定限幅代替饱和感知**（RC-AW6 / N-18）；**失败步照常输出**（RC-I11） |

### 5.2 借鉴项（**建议采纳**，须经后续阶段正式裁决）

| 编号 | 借鉴项 | 来源 | 落点 | 强度 |
|---|---|---|---|---|
| **B-01** | **控制器内部状态必须可观测**（积分项 + 饱和标志） | PX4 `getRateControlStatus`【P】 | 已由 D-028 / RC-I4 / AC-21 **要求**；实现时按此设计状态查询 | 已冻结，落地细化 |
| **B-02** | **D 项使用测量角加速度，而非误差差分** | PX4 `angular_accel` 输入【P】 | 已由 RC-U9 冻结同取向（我们用它，PX4 也用它——**独立实证**） | 已冻结 |
| **B-03** | **分配器回馈应传连续量** | PX4 代码内 TODO【P】 | 已由 D-034 / AC-14 实现（我们比他想的更进一步） | 已冻结 |
| **B-04** | **偏航权重**（提前降低偏航需求以避开不可实现区） | PX4 `MC_YAW_WEIGHT`【P】 | `control.rate` 可新增 `yaw_weight`（**新增键须走 ADR**，D-049）；`P3B1-O-*` 类登记 | 待裁决 |
| **B-05** | **参考输入的整形**（不让阶跃直接激励内环） | PX4 二阶参考模型【P】；ArduPilot `sqrt_controller`【G】 | 姿态环当前**无参考模型**（`P3B2-O-3`）；若要引入，其参数按 D-032 Q-2 归 `control.attitude.*` | 待裁决 |
| **B-06** | **每个可替换子系统提供 `init` + `test` 成对接口** | Crazyflie【P】 | 我们的对应物是 pytest 验证条目（`R1-V-*` / `R2-V-*`）+ 显式初始化 API | 文化契合，落地细化 |
| **B-07** | **`controlMode` 式"控制器声明自己输出什么量"** | Crazyflie【P】 | 已由**类型系统**表达（`Wrench` / `AttitudeCommand`，D-041） | 已冻结（更强） |

### 5.3 禁止采用项（**明文**）

| 编号 | 禁止项 | 来源 | 冲突的冻结项 |
|---|---|---|---|
| **X-01** | **欧拉角进入控制内部**（含 `capAngle` 类回绕补丁、角度模式设定值换算） | Crazyflie、Betaflight | N-16 / N-28 / AT-9 / AC-7e |
| **X-02** | **PWM / DShot / 归一化 `[-1,1]` 作为控制器输出** | Betaflight、PX4 | F3 / D-022 / N-04（`architecture.md`） |
| **X-03** | **在 mixer 内部做控制补偿**（含 ArduPilot 式分配层推力-力矩权衡、PX4 airmode） | ArduPilot【G】、PX4【P】 | **D-033**（`controller → wrench → mixer`）/ FB-4 / MI-3 |
| **X-04** | **用 clip 修复不可实现指令**（逐轴截断、负推力截 0、加法平移、混控后比例缩放） | PX4、Crazyflie、Betaflight | FB-1 / FB-2 / D-024（SA-3 是**全局比例缩放**，不是截断） |
| **X-05** | **参数硬编码 / 编译期宏 + 运行期覆盖的三来源** | Crazyflie、Betaflight | D-005 / D-007 / RC-P3 / AT-42 |
| **X-06** | **controller 读取 YAML 或依赖 `ParamLoader`** | （四者均不适用——它们各自有参数系统） | **D-038**：控制器只接受**注入**的增益对象与 `I` |
| **X-07** | **`rate expo` / 设定值曲线** | Betaflight【S】 | 会把非线性塞进设定值通道，控制器不再是单一数学对象（§2.3） |
| **X-08** | **D 项滤波 / 陷波滤波 / 偏航力矩低通** | Betaflight【S】、PX4【P】 | A-12（无噪声模型）+ N-10（避免无目标的新内部状态） |
| **X-09** | **饱和时自动清零积分** | Crazyflie、PX4（特定条件） | RC-AW4 / RC-I5（冻结不清零；禁运行中自动复位——等价于隐藏饱和事件，NF-1） |
| **X-10** | **NaN 作为控制流哨兵** | PX4 | V1 / V3（`architecture.md` N-02） |
| **X-11** | **异步消息总线 / 尽力而为的硬实时循环** | PX4【P】、Betaflight【S】 | `forbid_wall_clock: true` / F6 / N-03（我们要求显式顺序 + `step_index`） |
| **X-12** | **数字/归一化单位下的增益**（`int16` 执行机构级、PWM 计数） | Crazyflie、Betaflight | D-022 / RC-P3（增益量纲必须可解释：1/s、1/s²、无量纲） |

### 5.4 五条冻结约束的确认（指令要求逐条核对）

| 冻结项 | 内容 | 本次调研是否产生压力 | 结论 |
|---|---|---|---|
| **D-033** | `controller → wrench → mixer`；mixer 禁实现补偿 | ⚠️ ArduPilot/PX4 在**分配层**做推力-力矩权衡与 airmode，是"更省事"的做法 | **维持 D-033**。记入 X-03：任何权衡必须发生在**控制器侧**，或作为 `AllocationFailure` 的**上层显式决策** |
| **D-038** | 惯量 `I` 依赖注入；控制器不读配置、不依赖 `ParamLoader` | ❌ 无（四者的参数系统与我们的注入模型不同层面，不构成压力） | **维持 D-038**；四者对"参数可热更新"的追求**不是**我们的目标（我们要求可复现） |
| **D-034** | `AllocationFeedback` 六字段 | ❌ 无（PX4 的布尔回馈**弱于**我们，其 TODO 指向我们的方向） | **维持 D-034**，并确认为**强于全部四个参照实现**的特性 |
| **D-041** | `AttitudeCommand{omega_ref_body_radps, alpha_ref_body_radps2}` | ❌ 无 | **维持 D-041** |
| **D-051** | `kp_att_i = 0.1·kp_rate_i`（约束 `≤ 1/5` 不变） | ❌ 无（四者的级联比例各自硬编码或由参数给定，无对照价值） | **维持 D-051** |

---

## 6. Phase 3B-3b 实现建议（**不含任何代码**）

> 本节只给**接口建议 / 测试建议 / 风险点**。**禁止写代码**；
> 建议本身也不改变任何冻结项——若某建议需要改动冻结项，已明确标注"须走 ADR"。

### 6.1 RateController 实现建议

**接口建议**

| # | 建议 | 依据 |
|---|---|---|
| **R-1** | 构造期**注入**：`RateControlParams`（D-045 对象）+ `I`（3×3，D-038）+ `dt_control_s`（D-035 派生值）。**不注入** `QuadParams`、不注入路径、不读文件 | D-038 / RC-P1 |
| **R-2** | 单次更新签名（沿用 Phase 3B-1 草案，全关键字）：`update(*, omega_body, omega_ref, alpha_ref, feedback, ) -> Wrench`；`feedback: AllocationFeedback \| None` | RC-AW-T / AC-8 |
| **R-3** | 内部状态**恰好**四项：`ξ`（积分）、`g`（本步门控）、最近一次 `alpha`、饱和标志集合（输出限幅 / 积分限幅 / 分配缩放 / 分配失败）。**不引入**滤波状态、不引入"上一步设定值" | RC-I4 / A-03；**X-08 / X-07 禁止项** |
| **R-4** | 状态查询 API：`status()` 返回上述四项的**只读**快照（含 `step_index` 透传，便于与日志对齐） | RC-I4 / B-01 |
| **R-5** | **显式** `reset_integral()`；**不得**在 `update` 内部按条件自动复位 | RC-I5 / **X-09** |
| **R-6** | 顺序固定并写进 docstring：**先算 `e_ω` → 合 `u_cmd` → 限幅 `u` → 乘 `I` → 加陀螺前馈 → 组 `Wrench`**（推力分量由入参原样透传） | RC-U15 / RC-8 |
| **R-7** | 两个前馈开关**独立生效**，且**关闭后输出与"从未实现该通道"逐分量相等**（可测） | RC-FF2b / R1-V-09 |
| **R-8** | `ε_α`：倾向**实现层常量**（与 `ALLOCATION_TOLERANCE_RADPS2` 同类）。若选参数化，属 `control.rate` **新增键** ⇒ 须走 ADR | `P3B1-O-7` / D-049 |

**测试建议**（沿用 Phase 3B-1 §10 的 `R1-V-*` 编号，不新增编号空间）

| 优先级 | 条目 | 为什么必须 |
|---|---|---|
| **P0** | `R1-V-02`（闭环恒等 `ω̇_b = u`）、`R1-V-05`（门控不变性：`ξ` **逐分量完全不变**） | 前者证伪"控制律与 D-12 不匹配"，后者证伪"anti-windup 没实现" |
| **P0** | `R1-V-11`（失败步输出不变性） | D-028 的可执行形式；也是最容易被"顺手改一下"破坏的地方 |
| **P1** | `R1-V-03`（陀螺前馈消除耦合，含 `I` 非对角）、`R1-V-06`（冻结不清零 → 恢复无二次超调） | 前者用合成非对角 `I` 验证（得益于 D-038 的注入），后者是 RC-AW4 的行为证据 |
| **P1** | `R1-V-09`（前馈可关闭性）、`R1-V-12`（首步 `feedback=None`） | 开关语义与边界条件 |
| **P2** | `R1-V-08`（量纲一致性）、`R1-V-13`（无字面量）、`R1-V-07`（`dt` 纪律） | 纪律类，防"实现漂移" |

**风险点**

| # | 风险 | 缓解 |
|---|---|---|
| **RK-1** | **把 `I` 吸收进增益**（"反正对角，直接除一下"） | RC-U8 明文禁止；`R1-V-02` 在**非对角合成 `I`** 上断言会立刻失败 |
| **RK-2** | **把 `failure_reason` 当作控制分支**（"若是 NEGATIVE 就减增益"） | RC-AW0 禁止；用 `R1-V-11`（失败步输出不变）钉死 |
| **RK-3** | **对 `ω_ref` 做数值微分来造 `α_ref`** | RC-U10 / AT-31 禁止；测试应断言"缺 `α_ref` 时取显式零"（`R1-V-12`） |
| **RK-4** | **把 `ξ_max` 当成 anti-windup** | RC-I7；`R1-V-06` 必须用**未触及 `ξ_max`** 的场景证明门控独立生效 |
| **RK-5** | **顺手加一个滤波器**（对齐 Betaflight 习惯） | X-08 / N-10；代码评审检查项："本阶段是否新增了任何控制器内部状态？"（答案必须是"没有"） |

### 6.2 AttitudeController 实现建议

**接口建议**

| # | 建议 | 依据 |
|---|---|---|
| **A-1** | 构造期**注入** `AttitudeControlParams`（5 键）。**在注入时**把 `max_tilt_rad` 换算为 `e_sin_max = 2·sin(θ/2)`，**派生值不落盘、不作为字段持久化** | D-043 / AT-C4a / AT-41 |
| **A-2** | 单次更新签名：`update(*, q_wb, omega_body, reference, ) -> AttitudeCommand`。**不接收 `AllocationFeedback`**（D-036：无积分 ⇒ 无累积可冻结） | AT-36 / AC-16 |
| **A-3** | 输出**只含两个字段**：`omega_ref_body_radps`（必需）、`alpha_ref_body_radps2`（可选，缺失为**显式零**）。**不得**携带任何 `Wrench` 字段 | **D-041 / D-042** |
| **A-4** | **无内部状态**（除注入配置的派生常量）。若某实现想缓存"上一步误差"用于平滑 ⇒ **禁止** | AT-6 / AT-15 |
| **A-5** | 误差构造顺序固定：`q_e = q_wb* ⊗ q_ref_wb` → **最短路径** → `e_att = 2·vec(q_e)`；180° 用**确定性 tie-break** | AT-S4 / AT-S3' |
| **A-6** | 限幅：**倾斜**按 `e_sin_max` 做**方向保持**缩放（免 `asin`）；**偏航**单独 `sat`；两者**各自**置饱和标志 | AT-C4a/b/c |
| **A-7** | 饱和标志**必须可取出**（`tilt_limited` / `yaw_rate_limited`），供日志与验证 | AT-37 / A-03 |
| **A-8** | **不引入**二阶参考模型（除非负责人裁决 `P3B2-O-3`）；若引入，参数归 `control.attitude.*`（D-032 Q-2），且**不得**放进 `simulation_params.yaml` | `P3B2-O-3` / AC-37 |

**测试建议**

| 优先级 | 条目 | 为什么必须 |
|---|---|---|
| **P0** | `R2-V-11`（`ω_ref` 语义恒等：由 `q_ref(t)` 轨迹按 AT-I2 反解与输出一致） | 唯一的**跨环**恒等式；能同时证伪"误差复合顺序写反"与"`ω_ref` 被当世界系量"——而**悬停测试对这两者完全不敏感** |
| **P0** | `R2-V-02`（三条符号自检，含**偏航**） | 偏航符号错误在悬停中不可见 |
| **P0** | `R2-V-07`（无积分：输出只依赖当步输入）、`R2-V-08`（不消费反馈：接入任意 `AllocationFeedback` 输出不变） | D-036 与 AT-36 的可执行形式 |
| **P1** | `R2-V-03`（最短路径：`θ ∈ (π, 2π)` ⇒ `|e_att| ≤ 2`）、`R2-V-04`（小角极限） | AT-S1…AT-S3' 与 AT-E4 |
| **P1** | `R2-V-10`（限幅保持倾斜方向比例 + 两标志各自置位） | AT-C4 的三条子条款 |
| **P1** | `R2-V-05`（级联分离：`kp_att ≤ kp_rate/5` 且 **baseline = 0.1·kp_rate**） | AT-N7 / **D-051**；跨环稳定性的唯一条件 |
| **P2** | `R2-V-12`（前馈零缺省）、`R2-V-13`（无字面量） | 纪律类 |

**风险点**

| # | 风险 | 缓解 |
|---|---|---|
| **RK-6** | **复合顺序写反**（`q_ref* ⊗ q_wb`） | AT-7；`R2-V-01`/`R2-V-11` 会失败，但**必须实现该断言**才有效 |
| **RK-7** | **忘了把 `ω_b` 接进来**（速率前馈通道在代数上依赖 `ė_att = ω_ref − ω_b`） | AT-5 注；接口签名 `update(*, q_wb, omega_body, reference)` 就把它变成必填参数 |
| **RK-8** | **在姿态环里加 D 项**（"顺手加阻尼"） | AT-21 禁止（双重阻尼、参数不可归因）；评审检查项："本环是否读了 `ω_b` 用于反馈？"（只允许用于 AT-5 注的代数依赖） |
| **RK-9** | **把 `e_sin_max` 落盘或用 `asin`** | AT-C4a / AT-39；`R2-V-13` 的字面量扫描 + 配置键集断言 |
| **RK-10** | **姿态环执行器输出越权**（顺手写 `Wrench`） | D-041/D-042；`test_interface__attitude_command__has_no_wrench_field_anywhere` 已在 3B-3a 建立 |

### 6.3 跨环建议

| # | 建议 |
|---|---|
| **C-1** | 实现顺序：**`controllers/rate` 先行**（含唯一 anti-windup），再 `controllers/attitude`。理由：姿态环的 P0 测试 `R2-V-11` 需要速率环作为对端才能构成跨环恒等 |
| **C-2** | 先写 `R1-V-02` 与 `R2-V-11` 两个**恒等式测试**，再写实现代码（P3 原则：数学 → 测试 → 实现） |
| **C-3** | 两环**共用** `dt_control_s`（D-035 派生），**不新增**任何时间参数 |
| **C-4** | 日志/状态字段名与 `AllocationFeedback` / `AttitudeCommand` 的字段名**逐字一致**，便于 D-028 的四字段记录与 S-37 验证 |

### 6.4 建议新增的待裁决项（**登记，不自行裁决**）

| ID | 事项 | 建议 |
|---|---|---|
| **R3B-O-1** | 是否引入**偏航权重** `control.rate.yaw_weight`（B-04）？ | 建议 **v1 不引入**：新增键须走 ADR（D-049），且当前无 `AllocationFailure` 统计来证明收益。可先实现、后按数据决定 |
| **R3B-O-2** | 是否引入**二阶参考模型**（B-05，`P3B2-O-3`）？ | 建议 **v1 不引入**：会新增控制器内部状态，与"最小验证面"取向相反 |
| **R3B-O-3** | `ξ` 限幅从**状态侧**改为**输出侧**（Betaflight 式）？ | 建议 **v1 维持状态侧**（CH-4 已冻结）；若 Phase 6 数据表明恢复过慢再评估——**任何改动须走 ADR** |
| **R3B-O-4** | 是否增加"**设定值变化率**触发条件积分"（B-06/积分松脱思想）？ | 建议 **v1 不引入**（默认关闭），仅登记：我们的门控触发源已经是**执行能力**，多一个触发源会增加验证组合 |
| **R3B-O-5** | Betaflight / ArduPilot 的**钉住快照**是否补齐？ | **建议补齐**（见 §7.3）：本次环境无法拉取源码，导致这两个项目只有【S】/【G】级证据 |

### 6.5 若要把【S】/【G】级证据升级为【P】级

任何基于 Betaflight / ArduPilot 的具体实现细节（**变量名、阈值的具体行为、限幅的确切数学形式**）
**必须**先完成下列步骤，**否则不得写入 `controllers/**`**：

1. 在**仓库外**的临时区克隆该项目，`git checkout` 到**钉住的 commit**（并把 SHA 记入文档）；
2. 通读目标文件，把结论改为"文件 + 符号"级引用；
3. 更新本文对应章节的【S】/【G】标记为【P】；
4. 只有此时，该结论才可进入 `docs/control/` 的实现设计或代码评审依据。

---

## 7. 证据局限与方法论声明（必读）

### 7.1 本次调研的采集环境限制（**如实记录**）

本次运行环境的网络**只能访问搜索接口**：

| 通道 | 结果 |
|---|---|
| 直接 HTTPS 访问 `api.github.com`（取 commit SHA） | ❌ 失败（SSL 连接无法建立） |
| 拉取 `raw.githubusercontent.com` / `github.com` / `deepwiki.com` / 第三方镜像 | ❌ 全部被拒（域名解析到非公网地址） |
| 搜索接口 | ✅ 可用（但只返回**索引片段与链接**，不是可核对的原文） |

**后果（直接决定本文的证据分级）**：

* **PX4 与 Crazyflie**：本仓库 Phase 2.5 已在**离线**环境按钉住 commit 完成文件+符号级分析
  （`PX4_control_architecture.md` / `Crazyflie_control_architecture.md`），
  其 commit 为 `c4e4ef98e9d7` / `535ae54ce622`。本文这两部分**只引用该既有分析**，
  **未新增**未经核对的断言 ⇒ 【P】级。
* **Betaflight 与 ArduPilot**：**未**在本仓库的钉住清单内，且本次**无法**拉取源码。
  因此：**不给出 commit 级引用、不引用具体变量名作为实现依据、不声称逐行核对**。
  相关信息仅来自公开二手材料与公知架构，标注【S】/【G】⇒ **只可用于设计取向**。
  搜索检索到的相关公开材料包括：
  [Betaflight PID 控制器与电机混控概览](https://deepwiki.com/betaflight/betaflight/2.1-pid-controller-and-motor-mixing)、
  [Betaflight 官方 D 项滤波指南](https://betaflight.com/docs/wiki/guides/archive/Gyro-And-Dterm-Filtering-Recommendations-3-1)、
  [Betaflight PR #13525（积分限幅讨论）](https://github.com/betaflight/betaflight/pull/13525)、
  [Crazyflie 控制器概览](https://deepwiki.com/bitcraze/crazyflie-firmware/2.2-controllers)、
  以及一次搜索索引中出现的 Betaflight `pid.c` 片段快照（SHA `0b17191b8bd39ae5040b5b036eaf1c90f8e792be`，
  **仅由检索片段间接获得，本次未核对**）。

### 7.2 合规声明

1. **未复制任何上游源码进入本仓库**；`docs/reference_projects/` 内只有**分析文字**
   （架构说明与少量短引文，均标注来源）。
2. **未引入任何第三方依赖**；`pyproject.toml` 未改动。
3. **未修改** `core/**`、`controllers/**`、`configs/**`、`simulation/**`、`experiments/**`；
   `controllers/**/*.py` 仍为 **0**。
4. **许可证意识**：crazyflie-firmware 为 **GPL-3.0**，Betaflight 为 **GPL-3.0**，
   ArduPilot 为 **GPL-3.0**，PX4 为 **BSD-3-Clause**。本文**不构成衍生作品**，
   但**若将来要借鉴具体实现**（而非设计思想），**必须先处理许可证问题**——
   这条界限在动笔写代码之前就要明确（与 `controller_design_reference.md` 的立场一致）。

### 7.3 未完成项（本文的诚实缺口）

| 缺口 | 影响 | 后续动作 |
|---|---|---|
| Betaflight 无钉住 commit、无文件+符号级证据 | §2.3 的机制描述只能用于**取向**参考 | 按 §6.5 补齐（`R3B-O-5`） |
| ArduPilot 未通读 `AC_AttitudeControl` / `AP_Motors` | §2.4/§3.1 为架构级结论 | 按 §6.5 补齐 |
| PX4/Crazyflie 的**控制器算法内部细节**（如 PID 离散化、滤波系数）未通读 | 本文不含"照抄某常数"的可能，**这是有意的** | 无需补齐：我们不打算复制常数 |
| 未评估四者的**测试体系**（仅覆盖到"内部状态可观测"这一层） | `controller_design_reference.md` 已记该缺口 | 若需要，登记为后续调研项 |

---

## 8. 结论摘要

1. **数学形态上，本项目已经比四个参照实现更严格地冻结**（四元数 + 最短路径 + 无积分姿态环 +
   物理量接口）。本次调研**没有发现**需要修改任何冻结项的**数学**理由。
2. **四者真正可借鉴的是"工程习惯"**：内部状态可观测（B-01）、D 项用测量角加速度（B-02）、
   分配回馈传连续量（B-03）、参考输入整形（B-05）、`init`/`test` 成对（B-06）。
   其中 **B-01/B-02/B-03 已被我们的裁决覆盖**，B-04/B-05 是**待裁决**项。
3. **反例同样有价值**：四者普遍用 **clip / 截断 / 加法平移 / 内联混控 / 欧拉角 / 归一化输出**
   处理饱和与姿态——**每一条都对应我们的一条明文禁令**（X-01…X-12）。
   调研的价值之一是**确认这些禁令不是教条，而是对真实工程妥协的自觉取舍**。
4. **最强的一条差异**：在 **anti-windup 契约**上，**PX4 的布尔回馈弱于我们的 `AllocationFeedback`**，
   且 PX4 代码中的 TODO 正指向我们已实现的方向（D-034 / AC-14）。这是我们**唯一一处
   明确领先全部四个参照实现**的地方，值得在实现时保持并**用测试锁住**。
5. **下一步（Phase 3B-3b-1）** 的入口建议：先写 `R1-V-02` 与 `R2-V-11` 两个恒等式测试，
   再实现 `controllers/rate`，最后 `controllers/attitude`（§6.3 C-1/C-2）。
   **本阶段不进入 3B-3b-1**，等待审核。

---

> **评审请求**：请负责人确认
> ① 本文的证据分级与 §7 的诚实缺口；
> ② §5.2 的借鉴项 **B-04（偏航权重）/ B-05（参考输入整形）** 是否纳入实现；
> ③ §6.4 新增的五项待裁决（`R3B-O-1…O-5`），特别是 **`R3B-O-5`（是否补齐
>   Betaflight/ArduPilot 的钉住快照）**——它决定本文哪些【S】/【G】结论可以升级为【P】。
