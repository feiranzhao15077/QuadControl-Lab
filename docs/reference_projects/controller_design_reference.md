# 控制器设计参考：开源飞控架构横向对比

> **本文件性质**：跨项目**综合结论**。逐项目的证据与引用见同目录三份分析文档：
> [`PX4_control_architecture.md`](PX4_control_architecture.md) ·
> [`PyBullet_simulation_architecture.md`](PyBullet_simulation_architecture.md) ·
> [`Crazyflie_control_architecture.md`](Crazyflie_control_architecture.md)
>
> **本文是 Phase 3（姿态与角速度控制）开始前的设计参考**，不含任何控制器实现，
> 不修改 `core/`，不引入第三方依赖。

---

## 0. 溯源与证据范围

三个项目均按**钉住的 commit** 阅读源码；引用任何结论时请连同 commit 一起引用。

| 项目 | 仓库 | 分支 | commit | 本文覆盖文件数 |
|---|---|---|---|---|
| PX4-Autopilot | `PX4/PX4-Autopilot` | `main` | **`c4e4ef98e9d7`** | 29 |
| gym-pybullet-drones | `utiasDSL/gym-pybullet-drones` | `main` | **`7ebad1ecabd2`** | 7 |
| crazyflie-firmware | `bitcraze/crazyflie-firmware` | `master` | **`535ae54ce622`** | 14 |

合计 **50 个源文件**（约 392 KiB）。覆盖范围：

* **PX4**：`mc_pos_control`（PositionControl / ControlMath）、`mc_att_control`
  （AttitudeControl + 模块主文件 + 参数声明）、`mc_rate_control`、
  `lib/rate_control`（rate_control / gain_compression）、
  `lib/control_allocation`（ControlAllocation / PseudoInverse / SequentialDesaturation /
  ActuatorEffectiveness）、位置控制参数声明。
* **Crazyflie**：`stabilizer`、`controller` 分发与接口、`controller_pid`、
  `power_distribution_quadrotor`、`estimator` 接口、`param` 系统、
  `attitude_controller` / `position_controller` 接口。
* **gym-pybullet-drones**：`BaseControl`、`DSLPIDControl`、`CTBRControl`、
  `CtrlAviary`、`enums`。

**方法与合规声明**：

1. **未引入任何第三方依赖**，未把任何上游源码放入本仓库。源码仅下载到
   **本仓库之外**的临时目录用于阅读；`docs/reference_projects/` 内**只有分析文字**。
2. **未修改 `core/` 任何代码**，未实现任何控制器（`controllers/` 下 `.py` 文件数仍为 0）。
3. **未复制上游代码**。特别提醒：crazyflie-firmware 为 **GPL-3.0**，
   若将来需要借鉴其具体实现，**必须先处理许可问题**——本分析不构成衍生作品，
   但这条界限必须在动手写代码前就明确。
4. 所有"上游怎么做"的陈述都对应具体文件/符号；所有"我们该怎么做"的陈述
   都是**本项目推论**，在文中以 A-xx / N-xx 编号单独列出，不与事实混淆。

**如何复现本分析**（不需要本机路径，任何人都可重跑）：

```bash
# 取出被分析的确切快照（下列 SHA 与 §0 表格一致）
for repo_sha in \
  "PX4/PX4-Autopilot:c4e4ef98e9d7" \
  "utiasDSL/gym-pybullet-drones:7ebad1ecabd2" \
  "bitcraze/crazyflie-firmware:535ae54ce622" ; do
    repo="${repo_sha%%:*}"; sha="${repo_sha##*:}"
    git clone --filter=blob:none --no-checkout "https://github.com/$repo" "/tmp/${repo##*/}"
    git -C "/tmp/${repo##*/}" checkout "$sha"
done
# 然后按各分析文档正文引用的路径与符号逐一核对
```

> 说明：本环境对 `git`（Windows schannel）与部分文档主机不可用，实际阅读是通过
> HTTPS 按 `raw.githubusercontent.com/<repo>/<sha>/<path>` 逐文件取回的；
> 上述 `git clone` 写法是等价且更完整的复现方式。文中每一条结论都注明了
> 文件与符号，因此**结论本身不依赖取源方式**。

---

## 1. 六个分析问题：结论摘要

| # | 问题 | 结论摘要 | 详见 |
|---|---|---|---|
| 1 | **控制数据流** `position → attitude → rate → motor` | 三者**都实现了这条链**，但**级间接口完全不同**：PX4 用 uORB 话题（异步、可独立频率），Crazyflie 用一个定时任务里的**顺序函数调用**（同步、显式顺序），gym-pybullet-drones 用 Python 对象方法（同步、控制外置）。**"层级"是共识，"接口形态"是分歧点** | §2 |
| 2 | **模块职责** controller / allocator / motor | 只有 PX4 把三者**都**做成独立模块；Crazyflie 有独立的 power distribution（但默认走 legacy 归一化混控）；gym-pybullet-drones **没有独立 allocator**（混控内联进控制器），电机模型在环境里 | §3 |
| 3 | **参数管理** | 三种范式：PX4 = **声明式 YAML + 富元数据**（unit/min/max/increment/理由）；Crazyflie = **链接期段注册 + 变量地址绑定**（运行期可变全局量）；gym-pybullet-drones = **URDF 资产 + 代码字面量双来源**（最弱）。**只有 PX4 的做法与我们相容** | §4 |
| 4 | **状态估计与控制器接口** | PX4 = uORB 话题（估计器可插拔、控制器只订阅话题）；Crazyflie = **窄结构体 + 测量队列**（`state_t` 出、`estimatorEnqueue` 入，最干净）；gym-pybullet-drones = **直接用真值观测，无估计器** | §5 |
| 5 | **哪些设计适合 QuadControl Lab** | 见 **§7**（A-01…A-21），其中 §7.1 为 Phase 3 立即适用的五项 | §7 |
| 6 | **哪些复杂功能暂不引入** | 见 **§9**（含 INDI/Mellinger/Lee/MRAC/UKF、airmode 全策略、失效处理、slew-rate、自适应增益、归一化缩放层等） | §9 |

---

## 2. 控制数据流对比

```
            position ──► attitude ──► rate ──► allocation ──► motor
PX4         [mc_pos_control] [mc_att_control] [mc_rate_control] [control_allocator] [驱动层]
            话题:vehicle_attitude_setpoint / vehicle_rates_setpoint / vehicle_thrust+torque_setpoint

Crazyflie   positionController() ─► attitudeControllerCorrectAttitudePID() ─► CorrectRatePID()
            ─► powerDistribution()  ─► powerDistributionCap()            （同一定时任务内顺序调用）

gym-pybullet DSLPIDControl._dslPIDPositionControl() ─► _dslPIDAttitudeControl() ─► RPM
            ─► CtrlAviary._preprocessAction() ─► 物理引擎
```

### 2.1 级间接口的四种抽象（这是最值得记录的一张表）

| 实现 | 控制器 → 分配器的量 | 证据 |
|---|---|---|
| **PX4** | **推力设定 + 力矩设定**（物理量，两个话题） | `MulticopterRateControl.cpp` 发布 `vehicle_thrust_setpoint` / `vehicle_torque_setpoint` |
| **Crazyflie（默认）** | `control_t{thrust, roll, pitch, yaw}`，**归一化整数**（`controlModeLegacy`） | `controller_pid.c`：`control->controlMode = controlModeLegacy;` |
| **Crazyflie（新路径）** | `control_t{thrustSi, torqueX/Y/Z}`，**物理量**（N / N·m，`controlModeForceTorque`） | `power_distribution_quadrotor.c` |
| **gym-pybullet-drones (DSLPID)** | 4 个 **PWM/RPM**（分配已内联） | `DSLPIDControl._dslPIDAttitudeControl` 末尾 |
| **gym-pybullet-drones (CTBR)** | **归一化推力 + 机体角速率** | `CTBRControl.computeControl` 返回 `norm_thrust, *body_rates` |

> **我们在这一维度上与 PX4 完全同构**：我们的 `Wrench(total_thrust_N, torque_body_Nm)`
> 即"推力 + 力矩"的物理量对，且在 **D-022** 上进一步冻结了分配器输出为 `n = ω²`。
> Crazyflie 的 `controlModeForceTorque` 与 CTBR 分别代表"物理量但含力矩"与
> "归一化推力 + 角速率"两种不同取舍——**CTBR 把速率环留在了控制器内部**，
> 因而不需要分配器知道力矩，代价是分配器无法独立验证。

### 2.2 三个"跨实现共性"（说明我们的冻结方向没错）

1. **都做"期望推力矢量投影到机体 z 轴"**：
   PX4 `ControlMath::thrustToAttitude`；gym-pybullet `max(0, target_thrust · R[:,2])`
   与 `CTBRControl` 的 `dot(tar_acc, rotate_vector([0,0,1], cur_quat))`。
   → 我们公式 **D-4**（`T·R_wb[:,2]`）就是这个运算。
2. **都由转速平方反解推力**：gym-pybullet `sqrt(scalar_thrust/(4·KF))`
   → 我们 **M-19**（`ω = √(T/k_T)`）。
3. **都由力臂与推力构造力矩**：Crazyflie `arm = 0.7071·ARM_LENGTH` + `0.25/arm·τ`
   → 我们 **X-3**（`a = L/√2`）+ **X-14**。**这是逐项吻合的独立实证**（见 §6.2）。

---

## 3. 模块职责对比

| 职责 | PX4 | Crazyflie | gym-pybullet-drones | **QuadControl Lab** |
|---|---|---|---|---|
| controller | 3 个独立模块（pos/att/rate） | 1 个可替换控制器（内含三级级联） | 1 个 Python 对象（内含级联） | `controllers/{rate,attitude,position}` |
| allocator | `lib/control_allocation`（6×N 通用，可插拔算法） | `power_distribution_*`（含 `controlMode`） | **无**（内联 `MIXER_MATRIX`） | `core/mixer`（X 型专用，闭式逆，公式 X-7/X-14） |
| motor | 效能矩阵 + 驱动层 | 常量（`THRUST_MAX`/`idleThrust`）+ 电调 | 环境内（URDF `kf`/`km`） | `core/motor`（`T=k_T n`, `Q=k_Q n`，公式 M-2/M-3） |
| 状态方程 | 未在本文范围 | 未在本文范围 | 环境内（`Physics` 枚举，含 `DYN` 显式模型） | `core/dynamics`（`ẋ = f(x,u,d)`，公式 D-17） |

**核心判断**：**只有"分配器独立成模块"这一条是三个项目都没做全的**——
PX4 做得最彻底（通用 6×N + 可插拔算法），Crazyflie 有独立文件但默认路径是 legacy 归一化混控，
gym-pybullet-drones 则完全没有。我们把这个边界画在**物理量 + 闭式解析逆**上，
使 **S-42（`mixer ∘ motor` 互逆）** 成为一条可执行的测试——这是三个项目都不具备的性质。

---

## 4. 参数管理对比

| 维度 | PX4 | Crazyflie | gym-pybullet-drones | **QuadControl Lab** |
|---|---|---|---|---|
| 载体 | 模块内 `*_params.yaml` → 代码生成 | C 源码内宏 + 链接器段 `.param.<组>` | URDF 资产（物理）+ Python 字面量（增益） | 单一 `configs/*.yaml` |
| 单位 | **显式 `unit:` 字段** | 无 | **无**（增益量纲不明） | **键名后缀**（`_kg`, `_radps`, …） |
| 上下限 | **`min`/`max`/`increment`/`decimal`** | 无 | 无 | **无（目前靠装载器手写 V1–V14）** ⚠️ |
| 物理意义 | `description.long` 写明量纲含义 | 部分注释 | 无 | 文档 + `meta` 引用 |
| 设计理由 | `description.long` 写明"为什么" | 部分注释 | 无 | ADR + `confirmed_items` |
| 可变性 | 运行期可改（地面站） | **可变全局变量（地址绑定）** | 运行期可改（`setPIDCoefficients`） | **冻结 dataclass，不可变** |
| 来源数 | 单一（生成代码） | 三来源（代码默认值 / 地面站 / 编译宏） | **双来源（URDF + 字面量）** | 单一（YAML，`null` 即硬错误） |
| 稳定性承诺 | 有分级参数集 | **`PARAM_CORE` = 承诺稳定的官方 API** | 无 | `schema_version` + ADR（语义相同，非字段） |

**结论**：

* 我们的**单一来源 + 不可变 + `null` 即硬错误**明显强于 Crazyflie 与 gym-pybullet-drones；
* 我们**唯一落后 PX4 的一项**：PX4 把 `min`/`max`/`unit` 放进数据，而我们把这些约束
  **手写在装载器代码里**。→ 见 §7 A-05（Phase 3 建议项，非阻塞）。
* **`PARAM_CORE` 的显式稳定性标记**值得借鉴为字段（§7 A-17）。

---

## 5. 状态估计 ↔ 控制器接口对比

| 实现 | 接口形态 | 可替换性 | 我们的评价 |
|---|---|---|---|
| **PX4** | uORB 话题：`vehicle_attitude` / `vehicle_angular_velocity` / `vehicle_local_position`；分配器经 `control_allocator_status.unallocated_torque` **回馈饱和** | 估计器可独立更换（`EKF2` 等） | 话题机制与我们确定性要求冲突（N-03），但**饱和回馈思想必须采纳**（A-01） |
| **Crazyflie** | **最干净的窄接口**：估计器**出** `state_t`；测量**入** `estimatorEnqueue(measurement_t)`（12 类标签联合 + 每类 inline 辅助）；控制器只读 `state_t`；**速率环直接读原始陀螺 `sensors->gyro`** | 枚举 + 函数表 + AutoSelect + OOT | **推荐作为 Phase 5 骨架**（A-16）。"内环绕开估计器延迟"是重要的时序设计 |
| **gym-pybullet-drones** | 无估计器，直接用真值观测（20 维切片） | — | 与我们 **A-12（Phase 5 前理想状态反馈）** 一致；但他们未在文档中强调这一前提，**我们已强制声明** |

> **一条实质性建议**：Crazyflie 让**速率环吃原始陀螺**、外环吃估计状态。
> 这提示我们 Phase 5 的估计器接口应当**允许按环选择数据源**，
> 而不是强制所有环都消费同一个估计状态。记入 §10 待裁决。

---

## 6. 架构总结

### 6.1 三种架构的"性格"

| | PX4 | Crazyflie | gym-pybullet-drones |
|---|---|---|---|
| 目标 | 量产级通用飞控 | 微型机载固件 | 控制研究仿真环境 |
| 组织原则 | **模块化 + 消息总线** | **单任务 + 固定顺序** | **环境与控制分离** |
| 参数 | 声明式、富元数据、可生成地面站 | 链接期注册、地址绑定 | URDF + 字面量 |
| 可替换性 | 高（模块、估计器、分配算法） | 高（枚举分发，但编译期剪裁） | 低（混控内联） |
| 可验证性 | 高（有单元测试文件，如 `*Test.cpp`） | 中（`test()` 自检接口） | 低（无测试，错误用 `exit()`） |
| 饱和处理 | clip + 序列去饱和 + **airmode** | clip + **加法平移 capping** | **clip** |

**三者共同的短板**（也是我们的机会）：**没有一个把"分配器无法兑现指令"当作一等可报告事件**。
PX4 最接近（`unallocated_torque` + `isCapped` 式报告），但它仍以 **clip 收尾**，
且**自己在代码里写了 TODO 承认布尔饱和标志的信息损失**。我们的
`AllocationFailure`（四个必录字段）+ `alpha` / `achieved_wrench` 是更严格的一档。

### 6.2 一条可核查的交叉验证（重要）

Crazyflie 的 `powerDistributionForceTorque` 与我们在 Phase 1 冻结的公式**逐项吻合**：

| Crazyflie | 我们的公式 |
|---|---|
| `arm = 0.707106781f * ARM_LENGTH` | **X-3** `a = L/√2` |
| `0.25f * thrustSi` | **X-14** 的 `T/4` 项 |
| `0.25f / arm * torqueX` | **X-14** 的 `τ_x/(4a)` 项 |
| `0.25f * torqueZ / THRUST2TORQUE` | **X-14** 的 `τ_z/(4k_Q)`，`ρ_TQ = k_Q/k_T`（**M-7**） |
| `thrust ± roll ± pitch ± yaw` | **X-14a…X-14d** 的符号结构 |

**意义**：我们在 Phase 1 从 Newton-Euler 独立推导、并用数值脚本验证过的解析分配，
在一款量产级开源飞控中以**完全相同的系数形式**存在。这是**外部实证**，
可以放心用于研究材料——同时它也让"我们与主流实现的差异**只在饱和策略**"
这一判断变得可核查。

### 6.3 我们与三者的关系定位

```
                       可替换性高
                            ▲
              PX4 ●         │
                            │
   Crazyflie ●              │        ★ QuadControl Lab
                            │        （窄而深的物理内核：
                            │          参数→状态→动力学→电机→分配，
                            │          每层冻结数学 + 交叉验证）
                            │
      gym-pybullet-drones ● │
                            └──────────────────────► 物理正确性的可验证深度
```

我们不追求"功能覆盖"，而是把**一条链路的每一环都做成可独立验证、且彼此互逆**。
三个参考项目在**广度**上都远超我们，在**单环可验证深度**上都不及我们——
这是 v2.0 的刻意定位。

---

## 7. 可借鉴设计（A-01 … A-21）

### 7.1 Phase 3 立即适用（五项）

| 编号 | 设计 | 来源 | 对 Phase 3 的具体做法 |
|---|---|---|---|
| **A-01** | **分配器 → 控制器的饱和回馈** | PX4 `MulticopterRateControl.cpp` | 按我们 **D-028** 的 `allocation_ok` 语义落地；并**采用 PX4 自己想去的方向**（其 TODO："send the unallocated value directly"）——传连续量（我们已有 `alpha` / `achieved_wrench`），不只传布尔 |
| **A-02** | **四元数非线性姿态控制 + 二阶参考模型 + 速率前馈** | PX4 `AttitudeControl.hpp`（算法出处：Brescianini/Hehn/D'Andrea 2013） | 姿态环首选结构。参考模型（`_omega_n = 50 rad/s`）把设定抹平并生成速率前馈，**避免阶跃进速率环** |
| **A-03** | **控制器内部状态可观测** | PX4 `getRateControlStatus(...)` | 控制器必须暴露积分项与饱和标志，供日志与 **S-37** 验证抗积分饱和 |
| **A-06** | **偏航权重** | PX4 `MC_YAW_WEIGHT`（默认 0.4）及其设计理由注释 | 引入偏航权重，**从源头降低** `AllocationFailure(NEGATIVE_COMPONENT)` 发生率（见 §10） |
| **A-22** | **内环使用原始陀螺而非估计状态** | Crazyflie `controller_pid.c`：`attitudeControllerCorrectRatePID(sensors->gyro...)` | 速率环直接吃隐含的最高带宽测量；**接口上允许按环选择数据源** |

### 7.2 后续阶段适用（不阻塞 Phase 3）

| 编号 | 设计 | 来源 | 阶段 |
|---|---|---|---|
| **A-04** | **推力矢量 ↔ 姿态显式互解 + 倾角限制**（`thrustToAttitude` / `bodyzToAttitude` / `limitTilt`） | PX4 `ControlMath.hpp` | Phase 4 |
| **A-05** | **参数元数据进数据**：`unit` / `min` / `max` / `increment` / 设计理由 → 使 V 规则**数据驱动** | PX4 `*_params.yaml` | Phase 4/6 |
| **A-07** | **优先级作为显式概念**（`constrainXY` v0 优先；`dropDependentAxes` 轴优先级） | PX4 | 记录备用 |
| **A-08** | **检测并记录不可独立实现的轴**（`_dropped_axes` 位掩码） | PX4 | ⚠️ 借数学、**必须报告**，绝不静默（见 N-05） |
| **A-09** | 环境只做"动作→物理→观测"，控制器在外部松耦合 | gym-pybullet-drones | Phase 6 |
| **A-10** | 物理后端可替换（黑盒引擎 vs 显式动力学） | `Physics` 枚举 | Phase 6 |
| **A-11** | 未建模效应拆成**可独立开关**的模块（地效/阻力/下洗各自开关） | `Physics` 枚举 | Phase 6（E-01/E-06） |
| **A-12** | 控制器接口**只暴露必要状态**（不含欧拉角与转速） | `BaseControl.computeControl` 签名 | Phase 3 接口设计原则 |
| **A-13** | **传感器采样与控制频率为整数倍关系** | `CtrlAviary`：`pyb_freq` 为 `ctrl_freq` 整数倍 | 可加入 `simulation_params.yaml` 校验 |
| **A-14** | 任务分层封装（`CtrlAviary` → `HoverAviary`/`VelocityAviary`） | gym-pybullet-drones | Phase 6 |
| **A-15** | **`init` + `test` 成对的可替换子系统** | Crazyflie `*Init/*Test` | 各阶段 |
| **A-16** | **估计器窄接口 + 测量队列**（`state_t` 出，`estimatorEnqueue` 入） | Crazyflie `estimator.h` | Phase 5 |
| **A-17** | **参数分级的稳定性承诺**（`PARAM_CORE`） | Crazyflie `param.h` | Phase 4/6 |
| **A-18** | **递增步计数器贯穿全链**（`stabilizerStep`） | Crazyflie `stabilizer.c` | Phase 6（用 `step_index`，**不引入 wall-clock**） |
| **A-19** | **主循环频率自监督** | Crazyflie `rateSupervisorTask` | Phase 6 |
| **A-20** | **`controlMode` 式"控制器声明自己输出什么量"** | Crazyflie `control_t` | 部分已由类型系统表达（`Wrench`） |
| **A-21** | `powerDistributionForceTorque` 的物理单位实现 | Crazyflie | **作为交叉验证证据采纳**（§6.2），不采纳代码 |

---

## 8. 不采用设计及原因（N-01 … N-32）

### 8.1 与本项目**冻结裁决直接冲突**（最高优先级）

| 编号 | 不采用 | 来源 | 冲突的冻结项 |
|---|---|---|---|
| **N-01** | **clip 作为饱和策略**（`clipActuatorSetpoint` / 归一化后截断） | PX4 | **FP-2 / FB-1**（D-024） |
| **N-22** | **负电机推力截断为 0** | Crazyflie | 同上 |
| **N-23** | **下限截断**（`capMinThrust`） | Crazyflie | 同上；且掩盖我们证明的 **P-2**（不可由缩放修复） |
| **N-15** | **在环境边界 `np.clip` 动作**（无报告、无缩放） | gym-pybullet | 同上 |
| **N-02** | **NaN 作为控制流哨兵**（停转电机 / 未提交设定值） | PX4 | **V1/V3**（我们的显式状态 + 硬错误纪律） |
| **N-24** | **参数与 C 全局变量地址绑定、运行期可变** | Crazyflie | **C2（只读）/ C3（无全局可变状态）** |
| **N-25** | **"代码值 + 地面站 + 编译宏"三来源参数** | Crazyflie | **D-005 / D-007**（单一来源，`null` 即错） |
| **N-12** | **控制增益硬编码为无量纲字面量** | gym-pybullet | 禁止硬编码清单（`parameter_management.md` §3） |
| **N-13** | **物理参数按 XML 下标从 URDF 读** | gym-pybullet | 静默取错风险 + 双来源 + 无法校验 |
| **N-14** | **冗余存储派生量**（`thrust2weight`） | gym-pybullet | `parameter_management.md` §6（派生量不存储） |
| **N-11** | **手写混控矩阵常量**（`MIXER_MATRIX`） | gym-pybullet | 明文禁止手工填写混控矩阵；我们由公式 X-7 派生 |
| **N-16** | **姿态环内做欧拉角往返** | gym-pybullet | 欧拉角**仅作派生输出**（`coordinate_system.md` §4/§7） |
| **N-28** | **控制器内部使用欧拉角状态** | Crazyflie | 同上 |
| **N-26** | **在控制器里就地打符号补丁**（`-gyro.y`、`-control->yaw`） | Crazyflie | 符号表已冻结（`coordinate_system.md` §8）；补丁意味着约定未统一 |
| **N-21** | **支持 + 配置（CF2P）** | gym-pybullet | 机架冻结为 **X**（CF-1/D-013），`FrameLayout` 只有 `X` |

### 8.2 与我们的**架构纪律**不符

| 编号 | 不采用 | 来源 | 原因 |
|---|---|---|---|
| **N-03** | **uORB 式异步消息总线** | PX4 | 与 `forbid_wall_clock: true` 的确定性定步长冲突；我们要求同步步进、单一状态 |
| **N-04** | **"配平点 + 线性化 + 归一化缩放"整层** | PX4 | 我们会话已在 Phase 2 冻结**物理量接口**（N / N·m / `n = ω²`，D-022）；引入归一化层会改变接口语义。**记录待多机型需求出现时再评估** |
| **N-05** | **静默轴降级**（`dropDependentAxes` 直接整行置零） | PX4 | 可借其**数学**（Gram–Schmidt/Cholesky 独立性检验），但输出必须是**报告**（AS-4） |
| **N-06** | **6 轴分配 / 倾斜旋翼**（`THRUST_X/Y`） | PX4 | 机架冻结 X 型 4 旋翼，水平推力分量恒零；会破坏公式 X-7 的冻结矩阵 |
| **N-08** | **执行机构变化率限幅（slew rate）** | PX4 | 会引入**新的执行机构状态**，而状态冻结为 **13 维不含旋翼状态**（CF-5/D-014）→ 破坏性变更 |
| **N-17** | **用欧拉角差分代替机体角速度做微分项** | gym-pybullet | 我们已有精确 `ω_b`（S-1），无理由退让；该库自己也承认这是弱点 |
| **N-18** | **固定积分限幅代替饱和感知的 anti-windup** | gym-pybullet | 无法区分"暂时饱和"与"长期饱和"；应采用 **A-01** |
| **N-19** | **错误处理用 `print + exit()`** | gym-pybullet | 直接终止进程；违反 **NF-3**（禁止自动终止实验，D-028） |
| **N-27** | **默认控制器用归一化整数单位（`/2` 折算的 legacy 混控）** | Crazyflie | 抹掉量纲 → 控制器↔分配器接口无法用物理量做单元测试 |
| **N-29** | **姿态环与速率环合并在同一接口** | Crazyflie | 削弱各自独立可测性；我们分属 `controllers/attitude` 与 `controllers/rate` |
| **N-30** | **同一固件内两套混控语义并存**（默认 legacy + 新 force/torque） | Crazyflie | 混控行为取决于控制器实现 → **不是单源**；我们只有一个冻结的 `A`（X-7） |
| **N-31** | **OutOfTree / 多控制器枚举分发的完整体系** | Crazyflie | 成倍放大测试面；我们每层一个冻结接口 |
| **N-32** | **编译期宏 + 运行期切换估计器/控制器** | Crazyflie | 会让"这份实验数据对应哪套实现"变得不可追溯；我们要求绑定 commit + 参数哈希 |
| **N-20** | **为 RL 引入 `gymnasium` 依赖** | gym-pybullet | 明确不引入第三方依赖；RL 不在目标内 |
| **N-07** | **执行机构失效处理**（`setHadActuatorFailure` 等） | PX4 | 超出 v1（`assumption.md` A-11 无故障建模）→ 记为未来扩展 |
| **N-09** | **自适应增益压缩**（`GainCompression`，Orr & Van Zwieten 谱阻尼器） | PX4 | 需振荡检测器与新状态；且该实现的参数在本版本挂在固定翼组 |
| **N-10** | **偏航力矩低通滤波**（`_output_lpf_yaw`） | PX4 | 引入控制器内部滤波器状态与相位滞后；在 **A-12 无噪声模型**下是无目标的复杂度。**记录待 Phase 5/6** |

---

## 9. 暂不引入的复杂功能（分阶段清单）

**明确排除在本阶段之外，且给出何时再评估**——避免"以后可能有用"式的范围蔓延。

| 功能 | 来源 | 何时再评估 | 前置条件 |
|---|---|---|---|
| INDI / Mellinger / Lee / Brescianini 非线性控制器族 | Crazyflie | 不在 v2 计划内 | — |
| MRAC 自适应控制 | gym-pybullet | 不在 v2 计划内 | — |
| UKF / EKF 估计器 | Crazyflie / PX4 | Phase 5 | `estimation.*` 参数与噪声模型先确认 |
| **airmode 全策略**（`mixAirmodeRP/RPY/Disabled`） | PX4 | **见 §10 待裁决** | 需先裁决 N-8 的 P-2 分支 |
| 序列去饱和（沿指定轴平移） | PX4 | 同上 | 同上 |
| `MINIMUM_YAW_MARGIN` 式偏航裕度保证 | PX4 | Phase 3 之后 | 需要先有偏航权重（A-06）的效果数据 |
| 执行机构失效 / 轴掉落 / `setHadActuatorFailure` | PX4 | Phase 6+ | 需要失效模型参数（当前 schema 未覆盖） |
| 执行机构 slew-rate 限幅 | PX4 | Phase 6+ | **需要状态扩维**（与 CF-5 冲突）→ 必须走 ADR |
| 参数归一化/线性化缩放层 | PX4 | 多机型需求出现时 | 会改变我们已冻结的物理量接口 |
| 增益压缩 / 自适应 | PX4 | Phase 6+ | 需噪声模型与振荡检测 |
| 地面效应 / 下洗 / 阻力 | gym-pybullet / PX4 | Phase 6 | `environment.*` 参数（E-01/E-06） |
| 电池电压补偿（`motorThrustBatComp*`） | Crazyflie | Phase 6+ | 需要电池模型参数 |
| uORB 式消息总线、多进程 | PX4 | 不计划 | 与确定性定步长冲突 |
| 强化学习环境 | gym-pybullet | 不计划 | 与项目目标无关 |
| `+` 配置 / 倾斜旋翼 / 6 轴分配 | gym-pybullet / PX4 | 不计划 | 机架已冻结为 X |

---

## 10. 对 Phase 3 的直接影响与待裁决问题

### 10.1 Phase 3 的实现约束（来自本次调研 + 既有冻结）

1. **环结构**：`controllers/rate`（内环）与 `controllers/attitude`（外环）**分属两个包**，
   各有一个冻结接口（不采用 Crazyflie 的合并接口，N-29）。
2. **姿态表示**：四元数/SO(3) 误差，**禁止欧拉角进入控制内部**（N-16/N-28）。
   姿态环状态为四元数，误差由公式 C-9/C-17 构造。
3. **抗积分饱和**：速率环**必须**接收分配结果状态（A-01 / D-028），
   且接口应传**连续量**（`alpha` / `achieved_wrench`）而非仅布尔。
4. **参考模型与速率前馈**（A-02）：建议引入二阶参考模型（对应 PX4 `MC_REF_W_N`），
   使姿态设定不直接阶跃进速率环。**这是新增的控制器状态**，需在设计时明确其
   数值方法参数（是否入 `simulation_params.yaml`）——**待裁决，见 §10.2 Q-2**。
5. **偏航权重**（A-06）：建议引入，理由是有**量化收益**——降低
   `AllocationFailure(NEGATIVE_COMPONENT)` 发生率（§6 与 `mixer_model.md` §6.4）。
6. **控制器内部状态可观测**（A-03）：积分项、饱和标志必须可取出，
   否则 S-37 无法验证。
7. **不得引入新状态到 `QuadState`**：13 维已冻结（CF-5）。控制器**自身的**
   内部状态（积分项、参考模型）属于控制器对象，**不得混入 `QuadState`**。

### 10.2 待负责人裁决

| 编号 | 问题 | 背景 | 建议 |
|---|---|---|---|
| **Q-1** | **是否采用 PX4 的 airmode 思路来处理我们的 P-2？** | 我们证明 `n⁰_i < 0` 不可由缩放修复，唯一可行方向是**增大总推力**或减小指令力矩。PX4 `mixAirmodeRP` 正是"按需增大推力以兑现 roll/pitch" | **建议：不在 Phase 3 引入**（它属于分配器策略，且会改变 `achieved_wrench` 的语义）。但应把它登记为 **N-8 的一个正式候选**（当前 N-8 的候选是"仅报告 / 减小力矩 / QP"） |
| **Q-2** | **二阶参考模型的参数放哪里？** | 新增控制器状态与带宽参数 | 建议：带宽/前馈增益放 `control.attitude` 分组；**是否加入 `simulation_params.yaml`** 需明确（我倾向"不放"——它是控制设计参数，不是数值方法参数） |
| **Q-3** | **速率环的数据源是否允许绕过估计器（用原始陀螺）？** | Crazyflie 实践（A-22）；我们 Phase 5 前是理想反馈（A-12），尚无区别 | 建议：**接口上预留**（速率环签名接受 `angular_velocity_body_radps` 而不问来源），实现上 Phase 3 直接取 `state`，Phase 5 再决定 |
| **Q-4** | **是否现在就把 `min`/`max`/`unit` 写进 `quad_params.yaml`？** | A-05：可使 V 规则数据驱动 | 建议：**Phase 3 之后再动**——它会改动已冻结的 schema（需提升 `schema_version` + ADR），与 Phase 3 目标无关 |

---

## 11. 证据局限与方法论声明

1. **本文不是全仓库审计**。50 个文件覆盖了"控制链"的主干，但三份分析文档各自
   列出了未读文件（例如 PX4 的 `ActuatorEffectivenessMultirotor` 具体实现、
   gym-pybullet 的 `BaseAviary.py`、Crazyflie 的各控制器算法实现）。
   **未读部分可能改变局部判断**，但不影响本文的核心结论——因为核心结论只依赖
   已读文件的**接口与结构**，而非实现细节。
2. **"不采用"的判定标准**：只有当上游做法**与本项目已冻结的裁决或纪律冲突**，
   或**引入未建模的状态/依赖**时，才列入 §8。纯粹的"我们暂时不需要"归入 §9，
   不与"不采用"混淆。
3. **所有上游结论都可反驳**：每一条都给出了文件与符号，任何人可用
   §0 的 commit SHA 复核。若发现本文与源码不符，**以源码为准**，本文应被修正。
4. **本文不构成对上游代码的许可主张**。特别是 crazyflie-firmware 为 GPL-3.0；
   本项目与其**无代码关系**，但若将来借鉴具体实现，须先处理许可。
