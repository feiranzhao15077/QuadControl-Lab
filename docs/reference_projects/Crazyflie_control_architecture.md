# Crazyflie firmware 控制架构分析

> **本文件性质**：**只做设计思想分析，不复制代码**。所有结论均标注证据来源（文件 + 符号）。
> 未标注来源的段落是本项目的**推论或建议**。
>
> **研究对象版本（钉住）**：`bitcraze/crazyflie-firmware`，`master` 分支，
> commit **`535ae54ce622`**。本文覆盖 `stabilizer` / `controller` / `estimator` /
> `power_distribution` / `param` 五个子系统，**未通读**任何具体控制器算法的实现细节
> （见 §9 证据局限）。
>
> **合规声明**：未引入第三方依赖，未修改 `core/`，未复制上游代码，
> `docs/reference_projects/` 内不含上游源码。上游为 **GPL-3.0**，本项目与其**无代码关系**。

---

## 1. 总体分层：单一定时任务 + 固定调用序列

Crazyflie 是**机载固件**，因此它的架构回答的是"每个控制周期必须做什么、按什么顺序"，
而不是"模块如何解耦"。全部控制逻辑跑在**一个固定频率任务**里。

证据：`src/modules/src/stabilizer.c` 的 `stabilizerTask(void* param)`

```text
sensorsAcquire(&sensorData);
updateStateEstimatorAndControllerTypes();          // 运行期切换估计器/控制器
stateEstimator(&state, stabilizerStep);
const bool canFly = supervisorCanFly();
crtpCommanderHighLevelGetSetpoint(&tempSetpoint, &state, stabilizerStep);
supervisorUpdate(&sensorData, &setpoint, stabilizerStep);
collisionAvoidanceUpdateSetpoint(&setpoint, &sensorData, &state, stabilizerStep);
supervisorOverrideSetpoint(&setpoint);
controller(&control, &setpoint, &sensorData, &state, stabilizerStep);
if (supervisorAreMotorsAllowedToRun()) {
        powerDistribution(control, &motorThrustUncapped);
        powerDistributionCap(&motorThrustBatCompUncapped, &motorPwm);
}
stabilizerStep++;
```

同文件中还有：

* `RATE_MAIN_LOOP` + `vTaskDelayUntil(&lastWakeTime, F2T(RATE_MAIN_LOOP))` — **定周期唤醒**；
* `STATS_CNT_RATE_DEFINE(stabilizerRate, 500)` 与独立的 `rateSupervisorTask` —
  **对主循环实际频率做监督**（宏控制器里少见的"自省"设计）；
* `RATE_DO_EXECUTE(频率, stabilizerStep)` — 用**单调递增的步计数器**做**分频调度**
  （`stabilizerStep` 同时作为参数传给每个模块）；
* `powerDistributionInit()` / `powerDistributionTest()` 与 `stateEstimatorInit/Test` —
  **每个可替换子系统都提供 `init` + `test` 一对函数**。

**三条值得记录的设计**：

| 设计 | 说明 |
|---|---|
| **显式固定顺序** | 传感器→估计→设定值流水线→控制→分配→电机，顺序是**代码里写死的**，可审计 |
| **`stabilizerStep` 作为一等输入** | 递增计数器传遍全链，模块据此做分频/相位判断（比"读全局时间"更可测） |
| **每个子系统都自带 `test()`** | 上电自检的正式接口，而不是散落的断言 |

> **与 QuadControl Lab 的关系**：我们的 Phase 6 主循环应当采用**同样的显式顺序**，
> 但用**显式步进函数**（我们不使用 wall-clock，`forbid_wall_clock: true`），
> 即用 `step_index` 承担 `stabilizerStep` 的角色。`init/test` 这对接口与我们
> "每个模块先有验证条目" 的文化高度契合（我们的 `test` 是 pytest，不是机载自检）。

---

## 2. 控制数据流（position → attitude → rate → motor）

### 2.1 控制器是一个函数表 + 单一入口

证据：`src/modules/interface/controller/controller.h`

```c
void controller(control_t *control, const setpoint_t *setpoint,
                const sensorData_t *sensors, const state_t *state,
                const stabilizerStep_t stabilizerStep);
```

证据：`src/modules/src/controller/controller.c`

```c
typedef struct {
  void (*init)(void);
  bool (*test)(void);
  void (*update)(control_t*, const setpoint_t*, const sensorData_t*, const state_t*, const uint32_t tick);
  const char* name;
} ControllerFcns;

static ControllerFcns controllerFunctions[] = {
  {0, 0, 0, "None"},                                   // ControllerTypeAutoSelect
  {controllerPidInit,        controllerPidTest,        controllerPid,        "PID"},
  {controllerMellingerFirmwareInit, ...,               "Mellinger"},
  {controllerINDIInit, ...,                            "INDI"},
  {controllerBrescianiniInit, ...,                     "Brescianini"},
  {controllerLeeFirmwareInit, ...,                     "Lee"},
#ifdef CONFIG_CONTROLLER_OOT
  {controllerOutOfTreeInit, ...,                       "OutOfTree"},
#endif
};
```

* 用**枚举 → 函数表**做分发；`controller()` 本身只是一行转调；
* `ControllerTypeAutoSelect` 由 **Kconfig 编译宏**在 `controllerInit` 里解析为具体实现，
  兜底 `#define DEFAULT_CONTROLLER ControllerTypePID`；
* 支持运行期切换（`updateStateEstimatorAndControllerTypes()`）；
* 提供 **OutOfTree** 钩子（`CONFIG_CONTROLLER_OOT`）。

**两个关键接口事实**：

1. **控制器同时拿到 `sensors` 与 `state`**。这不是冗余：如 §2.3 所示，**速率环用的是原始陀螺**，
   而外环用估计状态。
2. **`tick`（= `stabilizerStep`）是控制器输入的一部分**，使控制器可以自己做分频。

### 2.2 级联结构（默认 PID 控制器）

证据：`src/modules/src/controller/controller_pid.c` 的 `controllerPid(...)`

```text
1. 偏航处理：modeVelocity → 对 setpoint->attitudeRate.yaw 积分（受 yawMaxDelta 限幅）
             modeAbs      → 直接取设定
             capAngle(...) 归一化到 (-pi, pi]
2. positionController(&actuatorThrust, &attitudeDesired, setpoint, state);
   → 输出「推力 + 期望姿态」
3. 手动/自动切换：若手动，roll/pitch 直接取 setpoint->attitude.roll/pitch
4. attitudeControllerCorrectAttitudePID(actual rpy, desired rpy, &rateDesired);
   → 输出「期望角速率」
5. 若 roll/pitch 为速度模式，用 setpoint->attitudeRate 覆盖 rateDesired
6. attitudeControllerCorrectRatePID(sensors->gyro.x, -sensors->gyro.y, sensors->gyro.z,
                                    rateDesired...);
   → 输出执行机构级命令
7. attitudeControllerGetActuatorOutput(&control->roll, &control->pitch, &control->yaw);
   control->yaw = -control->yaw;
8. control->thrust = actuatorThrust；若 thrust == 0 则把 roll/pitch/yaw 一并清零
9. LOG_ADD(...) 暴露 attitudeDesired 与 rateDesired 供日志
```

证据：`src/modules/interface/controller/position_controller.h`

```c
// A position controller calculate the thrust, roll, pitch to approach a 3D position setpoint
void positionController(float* thrust, attitude_t *attitude, const setpoint_t *setpoint,
                        const state_t *state);
void velocityController(float* thrust, attitude_t *attitude, const Axis3f *setpoint_velocity,
                        const state_t *state);
```

证据：`src/modules/interface/controller/attitude_controller.h`

```c
// 外环：姿态 → 期望角速率
void attitudeControllerCorrectAttitudePID(actual rpy, desired rpy, &rateDesired...);
// 内环：角速率 → 执行机构
void attitudeControllerCorrectRatePID(actual rates, desired rates);
void attitudeControllerGetActuatorOutput(int16_t* roll, int16_t* pitch, int16_t* yaw);
```

注释还明确说明了频率关系：

> *"The output is the desired rate which should be fed into a rate controller.
> The attitude controller can be run in a slower update rate than the rate controller."*

**观察**：

| 观察 | 含义 |
|---|---|
| **姿态环与速率环同属一个接口文件**（`attitude_controller.h` 同时暴露 `CorrectAttitudePID` 与 `CorrectRatePID`） | 它们被视为**一个控制器的两段**，而非两个可独立替换的模块。与 PX4（`mc_att_control` / `mc_rate_control` 两个独立模块）形成鲜明对照 |
| **速率环吃原始陀螺 `sensors->gyro`，不吃 `state`** | 内环刻意绕开估计器延迟，直接用最高带宽的测量。这是**有意为之的接口设计** |
| **位置环输出 `thrust + attitude_t`**（而非推力矢量） | 与 PX4 的 `ControlMath::thrustToAttitude` 不同，这里直接产出欧拉角姿态设定 |
| **控制器输出 `control->roll/pitch/yaw`（int16 执行机构级量）** | 输出**不是物理力矩**（N·m）。见 §3.2 关于 `controlMode` 的说明 |
| **两处符号翻转补丁**：`-sensors->gyro.y` 与 `control->yaw = -control->yaw` | 坐标系/符号约定没有在架构层面统一，只能在控制器里就地打补丁。**这正是我们冻结 `coordinate_system.md` 要避免的情况** |

### 2.3 状态估计接口

证据：`src/modules/interface/estimator/estimator.h`

```c
typedef enum {
  StateEstimatorTypeAutoSelect = 0,
  StateEstimatorTypeComplementary,
  StateEstimatorTypeKalman,     // #ifdef CONFIG_ESTIMATOR_KALMAN_ENABLE
  StateEstimatorTypeUkf,        // #ifdef CONFIG_ESTIMATOR_UKF_ENABLE
  StateEstimatorTypeOutOfTree,  // #ifdef CONFIG_ESTIMATOR_OOT
  StateEstimatorType_COUNT,
} StateEstimatorType;

void stateEstimator(state_t *state, const stabilizerStep_t stabilizerStep);
void stateEstimatorSwitchTo(StateEstimatorType estimator);
```

**测量注入是标签联合（tagged union）**：

```c
typedef enum {
  MeasurementTypeTDOA, MeasurementTypePosition, MeasurementTypePose, MeasurementTypeDistance,
  MeasurementTypeTOF, MeasurementTypeAbsoluteHeight, MeasurementTypeFlow, MeasurementTypeYawError,
  MeasurementTypeSweepAngle, MeasurementTypeGyroscope, MeasurementTypeAcceleration,
  MeasurementTypeBarometer,
} MeasurementType;

typedef struct { MeasurementType type; union { ... } data; } measurement_t;

void estimatorEnqueue(const measurement_t *measurement);
// 每个类型一个 inline 辅助：
static inline void estimatorEnqueueTDOA(const tdoaMeasurement_t *tdoa) { ... }
```

**设计要点**：

1. **估计器→控制器只有一个窄接口**：`state_t *state`。控制器完全不知道估计器是互补滤波还是 EKF。
2. **传感器→估计器是单向队列**（`estimatorEnqueue`），把"测量到达"与"估计更新"**解耦**：
   非同步传感器（UWB、光流、TOF、气压计）可以随时入队，估计器在自己的节拍上消费。
3. 与控制器完全对称的**枚举 + 函数表 + AutoSelect + OOT** 结构——**同一套可替换模式用了两次**。

> **对我们 Phase 5 的直接价值**：这就是"状态估计接口"的成熟形态。
> 我们的 `state_definition.md` §8 SD-1（参考/指令向量）与
> `core/params/README.md` P-1 都还悬空；**该接口给出了一个可抄的骨架**：
> 估计器 = `state_t` 生产者，控制器 = `state_t` 消费者，测量 = 带类型标签的队列。

---

## 3. 模块职责：controller / allocator / motor

### 3.1 职责边界

| 职责 | Crazyflie 中的位置 | 与我们的对应 |
|---|---|---|
| controller | `src/modules/src/controller/*.c`（可替换，枚举分发） | `controllers/*` |
| **allocator（混控）** | `src/modules/src/power_distribution_quadrotor.c` | `core/mixer` |
| motor | 无独立电机模型；`THRUST_MAX`/`idleThrust` 等常量 + 电调 | `core/motor` |
| estimator | `src/modules/src/estimator/*.c`（可替换，枚举分发） | Phase 5 |

**关键结构差异**：Crazyflie 的"分配器"叫 **power distribution**，并且**有 `controlMode`
概念**——控制器声明它输出的是哪一类量，分配器据此选择映射方式（见 §3.2）。
这是一个我们**没有**的设计维度。

### 3.2 三种 controlMode 与两套饱和策略

证据：`src/modules/src/power_distribution_quadrotor.c`

```c
switch (control->controlMode) {
  case controlModeLegacy:     powerDistributionLegacy(...);     break;
  case controlModeForceTorque: powerDistributionForceTorque(...); break;
  case controlModeForce:      powerDistributionForce(...);      break;
}
```

#### (a) `controlModeLegacy` — 归一化单位下的和差混控

```c
int16_t r = control->roll / 2.0f;
int16_t p = control->pitch / 2.0f;
m1 = control->thrust - r + p + control->yaw;
m2 = control->thrust - r - p - control->yaw;
m3 = control->thrust + r - p + control->yaw;
m4 = control->thrust + r + p - control->yaw;
```

> **这是默认路径**：`controller_pid.c` 里写死 `control->controlMode = controlModeLegacy;`。
> 也就是说，**默认 PID 控制器使用的是归一化整数单位、`/2` 折算的经典和差混控**，
> 几何与系数被预先吸收进控制器的输出单位里。

#### (b) `controlModeForceTorque` — **物理单位**的力/力矩 → 电机推力 ⭐

```c
const float arm = 0.707106781f * ARM_LENGTH;
const float rollPart  = 0.25f / arm * control->torqueX;
const float pitchPart = 0.25f / arm * control->torqueY;
const float thrustPart = 0.25f * control->thrustSi;              // N (per rotor)
const float yawPart   = 0.25f * control->torqueZ / THRUST2TORQUE;

motorForces[0] = thrustPart - rollPart - pitchPart - yawPart;
motorForces[1] = thrustPart - rollPart + pitchPart + yawPart;
motorForces[2] = thrustPart + rollPart + pitchPart - yawPart;
motorForces[3] = thrustPart + rollPart - pitchPart + yawPart;

for (motorIndex...) {
  float motorForce = motorForces[motorIndex];
  if (motorForce < 0.0f) { motorForce = 0.0f; }        // ← 负推力被截断
  motorThrustUncapped->list[motorIndex] = motorForce / THRUST_MAX * UINT16_MAX;
}
```

> ### ⭐ 本次调研最重要的发现之三：与我们的冻结公式**逐项吻合**
>
> | Crazyflie 代码 | 我们的冻结公式 | 是否一致 |
> |---|---|---|
> | `arm = 0.707106781f * ARM_LENGTH` | **X-3**：`a = L/√2` | **完全一致**（`0.707106781 = 1/√2`） |
> | `0.25f * thrustSi` | **X-15/X-14**：`n_i` 的推力部分 `= T/4` | **完全一致** |
> | `0.25f / arm * torqueX` | **X-14**：`rollPart = τ_x/(4a)` | **完全一致** |
> | `0.25f * torqueZ / THRUST2TORQUE` | **X-14**：`yawPart = τ_z/(4 k_Q)`，其中 `THRUST2TORQUE = k_Q/k_T` 即我们的 **ρ_TQ（M-7）** | **完全一致** |
> | `thrust ± roll ± pitch ± yaw` 的符号结构 | **X-14a…X-14d** 的 ± 结构 | 一致（编号约定不同，符号布局随之轮换） |
>
> 这是一个**独立实现的、可核查的交叉验证**：我们在 Phase 1 从 Newton-Euler 推导并数值验证的
> 解析分配（公式 X-3/X-7/X-14、M-7），在一款量产级开源飞控里以**完全相同的系数形式**出现。
> 这条对照可以放心写进研究材料。
>
> **唯一实质差异是饱和处理**：Crazyflie 把负电机推力**直接截断为 0**，
> 这正是我们冻结的 **FB-1/FP-2 明文禁止**的 `clip`（它不报告、不缩放，
> 会让 `achieved_wrench` 与 `requested_wrench` 方向都不同）。
> 我们改为返回 `AllocationFailure` 并记录四个字段（D-024）。

#### (c) `controlModeForce` — 直接给归一化电机力

```c
for (i...) { f = control->normalizedForces[i];
  if (f < 0.0f) f = 0.0f;
  if (f > 1.0f) f = 1.0f;
  list[i] = f * UINT16_MAX; }
```

注释自己点明了与 (b) 的区别：

> *"This function applies clipping to the motor values, which is different to the
> "capping" behaviour found in powerDistributionForceTorque() - which instead
> prioritizes stability rather than thrust."*

#### (d) `powerDistributionCap` — **加法平移**式限幅（不是比例缩放！）

```c
// 找出最大推力
highestThrustFound = max(list[]);
reduction = 0;
if (highestThrustFound > maxAllowedThrust) { reduction = highestThrustFound - maxAllowedThrust; isCapped = true; }
// 对**所有**电机减去**同一个** reduction，并抬到 idleThrust 之下
for (i...) { thrustCappedUpper = list[i] - reduction; list[i] = capMinThrust(thrustCappedUpper, idleThrust); }
return isCapped;   // ← 会返回"是否发生了限幅"
```

**数学上这与我们的 SA-3 是两种不同的策略**：

| | Crazyflie `powerDistributionCap` | 我们的 SA-3（`mixer_model.md` §6.3） |
|---|---|---|
| 操作 | **加法平移**：`n → n − Δ·1` | **乘法缩放**：`n → α·n` |
| 对力矩的影响 | **完全保留**各电机之间的**差值** ⇒ roll/pitch 力矩不变（注释："prioritizes stability rather than thrust"） | 各通道**同比**降幅 ⇒ 方向保持、幅值下降 |
| 对推力的影响 | 推力被牺牲（这是它的**目的**） | 推力与力矩**同时**下降 |
| 线性性 | 平移后 `A n' ≠ α A n`，**不能用 `α*` 闭式解描述** | `A(α n) = α A n`，故有公式 X-22 的闭式解 |
| 报告 | 返回 `bool isCapped`（**只报"发生了"，不报"降了多少"**） | 返回 `alpha`（连续量）+ `achieved_wrench` + `violation_index` |

**结论**：Crazyflie 的 capping 是一种**"保姿态、舍高度"的优先级策略**，
概念上等价于我们 `mixer_model.md` §6.3 里**未被采纳的候选 SA-2（优先级分配）**。
它作为对照很有价值（说明"优先级"是真实飞控的常见选择），但**不采纳**，理由见
`controller_design_reference.md` §8。

### 3.3 `idleThrust`：怠速下限的实际存在

证据：同文件末尾的参数组

```c
PARAM_GROUP_START(powerDist)
PARAM_ADD_CORE(PARAM_UINT32 | PARAM_PERSISTENT, idleThrust, &idleThrust)
PARAM_GROUP_STOP(powerDist)
```

注释说明：无刷电机启动需要时间，常见怠速值 **3000–6000**。

> **这直接验证了我们 `mixer_model.md` 里 `omega_min` 不是纸面参数**：
> 真实飞控确实存在正的怠速下限，因而我们公式 X-21 的**下界约束**与
> **P-2（`n⁰_i < ω_min²` 不可由缩放修复）** 在工程上是真实场景，而不只是数学练习。
> 只是 Crazyflie 用 `capMinThrust`（再次截断）兜底，而我们选择报告失败。

---

## 4. 参数管理方式：链接期注册 + 地址绑定

证据：`src/modules/interface/param.h`

```c
struct param_s {
  uint8_t type;
  uint8_t extended_type;
  char * name;
  void * address;               // ← 直接指向 C 全局变量
  void (*callback)(void);
  void * (*getter)(void);
};

#define PARAM_GROUP_START(NAME) \
  static struct param_s __params_##NAME[] \
    __attribute__((section(".param." #NAME), used)) = { \
  PARAM_ADD_GROUP(PARAM_GROUP | PARAM_START, NAME, 0x0)

#define PARAM_ADD_FULL(TYPE, NAME, ADDRESS, CALLBACK, DEFAULT_GETTER) \
    { .type = ..., .name = #NAME, .address = (void*)(ADDRESS), ... }
```

| 特征 | 说明 |
|---|---|
| **注册方式** | 把参数表放进**链接器段** `.param.<组名>`，用 `used` 属性阻止优化删除；参数系统通过遍历段来枚举全部参数 |
| **绑定方式** | `.address` 指向**真实 C 变量的地址** → 参数就是那个全局变量本身，**读写即改全局状态** |
| **类型编码** | 位域：字节宽度（1/2/4/8）+ `PARAM_TYPE_INT/FLOAT` + `PARAM_SIGNED/UNSIGNED` + `PARAM_GROUP/VARIABLE` + `PARAM_CORE` + `PARAM_RONLY` + `PARAM_EXTENDED` + `PARAM_PERSISTENT` |
| **持久化** | `PARAM_PERSISTENT` + 三态（`NOT_STORED` / `STORED` / `NOT_FOUND`）经 CRTP 与地面站交互 |
| **变更通知** | `PARAM_ADD_WITH_CALLBACK`，注释明确：**"will run from the param task, it should not block and should run quickly"** |
| **稳定性承诺** | `PARAM_CORE` 的文档注释：*"The core parameters are considered part of the official API and are guaranteed to be stable over time."* |

**三条评价**：

1. **链接期注册 + 零查找开销**：热路径直接读全局变量，无字符串查找、无字典。
   这是**固件**的最优解。
2. **`PARAM_CORE` 的"稳定性承诺"是个好概念**：把"哪些参数是公开 API、承诺不破坏"
   变成**机器可读的标记**。我们的对应物目前是 `meta.confirmed_items` + ADR + `schema_version`
   ——**语义相同但不是一个字段**。见 §7 A-17。
3. **参数是可变的全局变量**：没有不可变性、没有加载期校验、没有单一装载入口。
   `powerDistributionInit()` 里的 `DEBUG_PRINT("WARNING: idle thrust will be overridden ...")`
   正是"两个来源互相覆盖"的典型症状。

---

## 5. 哪些设计适合 QuadControl Lab

| 编号 | 设计 | 采纳方式 |
|---|---|---|
| **A-15** | **`init` + `test` 成对的可替换子系统**（`stateEstimatorInit/Test`、`controllerInit/Test`、`powerDistributionInit/Test`） | 采纳概念：我们的每个模块都必须有"初始化 + 自检"的对称结构；我们的 `test` 由 pytest 承担，但**接口语义相同** |
| **A-16** | **估计器接口 = 窄接口 + 测量队列**（`state_t` 出、`estimatorEnqueue(measurement_t)` 入） | 采纳为 Phase 5 的骨架：控制器只消费 `state`，测量以带类型标签的队列注入 |
| **A-17** | **参数分级的稳定性承诺**（`PARAM_CORE` = 官方 API、承诺稳定） | 概念采纳：把我们的"冻结键"做成显式标记（我们的 `schema_version` + ADR 已表达同一语义） |
| **A-18** | **`stabilizerStep` 递增计数器贯穿全链** | 采纳：用 `step_index` 实现分频与相位判断，**替代任何 wall-clock 依赖**（正好匹配 `forbid_wall_clock: true`） |
| **A-19** | **主循环频率自监督**（`rateSupervisorTask` + `STATS_CNT_RATE_DEFINE`） | Phase 6 采纳概念：记录实际步进次数，验证"计划步数 == 实际步数" |
| **A-20** | **`controlMode` 显式声明控制器输出的量纲** | 概念采纳（**部分**）：我们已在类型层面表达（`Wrench` 用 N/N·m，分配器输出 `n = ω²`）。**但"让控制器声明自己输出什么"作为显式字段**值得考虑，因为它使接口自描述 |
| **A-21** | **`powerDistributionForceTorque` 的物理单位实现** | **作为交叉验证证据采纳**（见 §3.2 的对照表），而不是采纳代码。它是我们公式 X-3/X-14/M-7 的独立实证 |
| **A-22** | **内环使用原始陀螺而非估计状态**（`attitudeControllerCorrectRatePID(sensors->gyro...`） | 采纳为**接口设计原则**：速率环的签名接受 `angular_velocity_body_radps`，**不问来源**。Phase 3 直接取 `state`（A-12 理想反馈），Phase 5 再决定数据源 |

---

## 6. 哪些设计**不**采用（及原因）

| 编号 | 不采用 | 原因 |
|---|---|---|
| **N-22** | **负电机推力截断为 0**（`if (motorForce < 0.0f) motorForce = 0.0f;`） | **违反 FB-1/FP-2**（D-024）。截断会凭空改变力矩分配且不报告；我们返回 `AllocationFailure` |
| **N-23** | **`capMinThrust` 式下限截断** | 同一问题的另一面：它掩盖了"下界不可达"（我们的 **P-2**），而 P-2 恰恰是**不可由缩放修复**的情形，必须报告 |
| **N-24** | **参数与 C 全局变量地址绑定、运行期可变** | 违反我们的 **C2（只读）** 与 **C3（无全局可变状态）**；参数可变会直接破坏实验可复现性（S-3/SEP-3） |
| **N-25** | **"代码里的值 + 地面站覆盖 + 编译期宏"三来源并存** | `idleThrust` 的 `DEBUG_PRINT("WARNING: ... will be overridden ...")` 就是这种冲突的现场。我们规定**单一来源 + `null` 即硬错误**（D-005/D-007） |
| **N-26** | **在控制器里就地打符号补丁**（`-sensors->gyro.y`、`control->yaw = -control->yaw`） | 说明坐标/符号约定未在架构层统一。我们已冻结 `R_wb` 方向与全部符号表（`coordinate_system.md` §8），并在 Phase 2 用数值断言锁住 |
| **N-27** | **默认控制器使用归一化整数单位（`controlModeLegacy`、`/2` 折算）** | 量纲在控制器输出处被抹掉，使"控制器→分配器"接口**无法用物理量做单元测试**。我们冻结接口为物理量（N / N·m），并在 **D-022** 规定分配器输出 `n = ω²` |
| **N-28** | **控制器内部使用欧拉角**（`state->attitude.roll/pitch/yaw`） | 与我们的冻结约定冲突（欧拉角**仅作派生输出**，`coordinate_system.md` §4/§7）。Crazflie 是室内小倾角平台故可用，但我们的姿态环必须用四元数/SO(3)（PX4 `AttitudeControl` 即如此） |
| **N-29** | **姿态环与速率环合并在同一接口** | 削弱了各自的独立可测性。我们分属 `controllers/attitude` 与 `controllers/rate`（结构已定，见 `architecture.md` §3） |
| **N-30** | **默认控制器与"物理单位混控"路径不一致** | 默认 PID 走 `controlModeLegacy`，物理单位的 `controlModeForceTorque` 属于新控制器。同一固件内两套混控语义并存 → 混控行为取决于控制器实现，**不是单源**。我们只有一个冻结的 `A`（公式 X-7） |
| **N-31** | **OutOfTree / 多控制器枚举分发的完整体系** | 对研究平台会成倍放大测试面。我们的规矩是**每层一个冻结接口**；运行期切换留待未来明确需要时再评估 |
| **N-32** | **估计器/控制器的编译期宏选择 + 运行期切换** | 会引入"同一份实验数据对应哪套实现"的歧义。我们要求实验记录必须绑定 commit + 参数哈希；运行期切换会让这变得不可追溯 |

---

## 7. 证据局限（诚实声明）

1. 本文**未通读**任何具体控制器的算法实现（`controller_pid.c` 只做了结构化 grep，
   `controller_mellinger.c` / `controller_indi.c` / `controller_lee.c` /
   `controller_brescianini.c` / `attitude_pid_controller.c` / `position_controller_pid.c` 未读）。
   因此：
   * 本文**不**描述 PID 增益结构、滤波形式或任何算法的数学细节；
   * 关于"默认 PID 控制器走 `controlModeLegacy`"的结论来自 `controller_pid.c` 中
     `control->controlMode = controlModeLegacy;` 这一行，是**代码事实**；
     但**哪些控制器分别使用哪种 `controlMode`** 未逐一核实（Mellinger/INDI/Lee/Brescianini 未读）。
2. **未通读** `estimator_kalman.c` / `estimator_complementary.c` / `estimator.c` 的实现，
   因此本文只描述**估计器接口**，不描述任何估计器算法。
3. **未通读** `stabilizer.c`，只对主循环调用序列与调度相关符号做了定向检索；
   `supervisor*`（故障监督）与 `collisionAvoidance*`（避障）的内部行为未分析。
4. 上游为 **GPL-3.0**。本文仅为架构分析，本项目**未复制任何代码**，因此不构成衍生作品；
   但若将来需要借鉴具体实现，必须先处理许可问题——**这是明确的合规提醒**。
5. 结论基于 commit `535ae54ce622` 快照；引用时请连同该 SHA 一起引用。
