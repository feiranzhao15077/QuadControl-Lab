# PX4-Autopilot 架构调研

*面向 QuadControl Lab Phase 0.5 的开源飞控架构学习笔记；仅总结设计思想与模块边界，不复制第三方代码。*

---

## 📋 调研基线

本文以 PX4-Autopilot 官方仓库 `main` 分支在 2026-09-17 的快照为基线：提交 `fe87271f9cb918b12adb8608372e53f8d3e074f0`。PX4 是面向多种飞行器的完整飞控栈，因此本文只抽取与四旋翼控制链路直接相关的部分。[^1]

| 维度 | 观察结果 |
| --- | --- |
| 系统定位 | 飞控软件栈，覆盖飞行任务、估计、控制、执行器分配、驱动、通信与仿真 |
| 运行组织 | 功能以模块形式运行，模块之间主要通过异步发布/订阅消息总线交换数据 |
| 四旋翼关注入口 | `src/modules/mc_pos_control`、`mc_att_control`、`mc_rate_control`、`control_allocator`、`ekf2` |
| 仿真关注入口 | `src/modules/simulation`、`Tools/simulation`，以及外部 SITL/HITL 后端 |

## 🗂️ 目录结构

官方仓库的顶层组织体现了“平台、模块、库、工具、板级支持”分层。下面只保留与架构研究最相关的路径；它是目录语义的抽象，不是完整文件清单。[^1]

```text
PX4-Autopilot/
├── src/
│   ├── drivers/                  # 传感器、执行器与外设驱动
│   ├── lib/                      # 矩阵、PID、控制分配等可复用库
│   ├── modules/
│   │   ├── commander/            # 命令、模式与安全状态
│   │   ├── sensors/              # 传感器数据处理与发布
│   │   ├── ekf2/                 # 状态估计与多实例选择
│   │   ├── mc_pos_control/       # 多旋翼位置/速度控制
│   │   ├── mc_att_control/       # 多旋翼姿态控制
│   │   ├── mc_rate_control/      # 多旋翼角速度控制
│   │   ├── control_allocator/    # 控制量到执行器的分配
│   │   └── simulation/            # 仿真传感器、输出与内部仿真
│   ├── systemcmds/               # 系统级命令
│   └── include/                  # 公共接口
├── boards/                       # 飞控板级配置
├── ROMFS/                        # 启动脚本与运行时配置
├── Tools/simulation/             # Gazebo、jMAVSim 等仿真工具入口
├── msg/                          # 消息定义
├── test/ validation/             # 单元、集成与验证测试
└── cmake/ Makefile               # 构建与平台组织
```

从目录关系可以得到三个重要结论：

1. 控制器不是一个大文件，而是按位置、姿态、角速度拆成可独立调度的模块。
2. 执行器接口被单独抽象为 `control_allocator` 与输出模块，使“控制律”和“机架几何/输出通道”解耦。
3. 仿真既有 `Tools/simulation` 下的外部进程，也有 `src/modules/simulation` 下的飞控内部仿真能力；这让同一套控制模块可以在不同运行环境中复用。[^2]

## ⚙️ 核心模块

### Dynamics

PX4 飞行栈本身没有一个名为 `dynamics` 的统一刚体动力学目录。动力学主要由外部 SITL 仿真器、硬件在环链路，或内部的 SIH（Simulation In Hardware）模块承担；飞行控制模块通过消息接口消费估计状态，并发布控制设定值。SIH 将简化的飞行器模型、传感器模拟和执行器输入放在 PX4 内部，适合快速、确定性的闭环验证。[^6][^7]

这是一种“飞控栈与被控对象解耦”的工程选择：真实飞行时，被控对象是硬件；仿真时，动力学由所选后端提供。QuadControl Lab 可以先自研一个明确的六自由度刚体模型，把坐标系、单位、积分器、饱和与数值稳定性写成独立契约，再逐步接入 PyBullet 或其他后端。

### Motor model 与输出层

PX4 当前架构把“旋翼几何/效能”与“物理输出驱动”分开。`control_allocator/VehicleActuatorEffectiveness` 描述旋翼位置、旋向和控制效能；输出侧通过执行器消息、输出函数和硬件驱动把结果映射到 PWM、转速或其他执行器接口。飞行栈中不存在一个对所有硬件都适用的统一电机电气/机械动态模型；电调响应、推力曲线和仿真电机模型取决于硬件或仿真后端。[^3][^8]

对 QuadControl Lab 的启示是：第一阶段自研“静态推力/反扭矩映射 + 一阶电机响应”即可，同时显式区分 `motor_command`、`rpm`、`thrust` 和 `torque`。未来需要多机架、旋翼故障、倾转执行器或真实硬件输出时，再参考 PX4 的参数化效能矩阵和输出抽象。

### Mixer / Control allocation

PX4 新架构使用 control allocation 取代旧式固定 mixer。角速度控制器发布机体力矩和推力设定值，`control_allocator` 根据机架几何、执行器效能、输出约束和故障状态求解执行器命令，之后由输出模块完成通道映射与安全限制。这个边界比“在每个控制器里写一套四旋翼 mixer”更适合支持不同构型。[^3]

| 设计点 | PX4 的做法 | QuadControl Lab 建议 |
| --- | --- | --- |
| 输入 | 机体力矩与集体推力设定值 | 统一使用 wrench/setpoint 数据结构，明确坐标系 |
| 几何 | 独立的多旋翼 actuator effectiveness | Phase 0.5 先实现四旋翼 X 构型矩阵，接口预留任意旋翼数量 |
| 约束 | 输出限幅、优先级、失效处理与状态发布 | 先做饱和诊断，再做电机失效重分配 |
| 输出 | 执行器消息到具体硬件/仿真通道 | 将 allocator 与 motor model、仿真后端分层 |

PX4 的 control allocation 是 QuadControl Lab 后续最值得参考的成熟边界之一，但只借鉴职责划分和数据流，不移植实现。

### Controller

多旋翼控制采用级联结构：位置环产生速度目标，速度环产生加速度/推力与姿态目标，姿态环产生角速度目标，角速度环产生机体力矩与推力设定值。PX4 官方控制图将位置、速度、姿态和角速度控制拆开展示；姿态使用四元数，角速度环包含 PID、滤波和输出限制等工程环节。控制器通过消息总线连接，而不是互相直接调用。[^4]

QuadControl Lab 适合从最小可验证链路开始自研：`rate PID → attitude controller → position/velocity controller`。每一环都应能单独运行、记录误差与饱和状态，并通过测试验证单位、符号和坐标变换。未来涉及飞行模式、任务管理、复杂限幅与多构型时，可参考 PX4 的模块边界与参数组织。

### Estimator

`src/modules/ekf2` 是 PX4 的主要状态估计入口之一，内部包含 EKF 核心、传感器融合、参数组、估计器状态发布与多实例选择。它面向 IMU、GNSS、气压计、磁力计、光流、测距仪和外部视觉等多源输入，并向控制器提供姿态、局部/全局位置、速度、里程计及估计器状态。[^5][^9]

这类估计器的工程难点不只在滤波方程，还包括时间戳、传感器质量判定、延迟补偿、重置通知、实例切换和失效降级。QuadControl Lab 应先自研传感器接口、真值/噪声对照和互补滤波基线，再以 EKF 为独立实验分支；未来需要多传感器鲁棒性时参考 EKF2 的接口与故障管理思想。

### Simulation

PX4 提供多条仿真路径：外部 SITL 可连接 Gazebo、jMAVSim、FlightGear、JSBSim 等后端；HITL 让真实飞控板接收外部仿真传感器数据；SIH 则在飞控内部运行轻量动力学与传感器模拟。不同路径分别覆盖算法回归、真实时序/通信验证和硬件资源验证。[^6][^7]

QuadControl Lab 的仿真层应保持后端无关：先让 Python 纯动力学后端和 PyBullet 后端共享同一 `step(action, dt)` 语义，再用日志、随机种子和固定步长保证可复现。PX4 的多后端组织方式可作为未来扩展的参考。

## 🔄 典型数据链路

抽象为四旋翼闭环后，PX4 的关键链路可以概括为：

```text
模式/任务/遥控输入
        ↓
位置控制 → 姿态控制 → 角速度控制
        ↓          ↓          ↓
     速度/加速度  姿态目标  力矩/推力设定值
                              ↓
                   control allocator
                              ↓
                    执行器输出与驱动
                              ↓
                 真实飞行器或仿真后端
                              ↓
                 传感器处理 → EKF2 → 状态反馈
```

消息总线把这条链路中的模块连接起来，因此每个模块可以独立替换、记录和测试；这也是 QuadControl Lab 未来建立实验总线时值得借鉴的地方。[^2]

## 🎯 QuadControl Lab 适配建议

| 模块 | 适合 QuadControl Lab 自研的部分 | 未来适合参考 PX4 的部分 | 建议阶段 |
| --- | --- | --- | --- |
| Dynamics | 六自由度刚体、重力/气动简化、数值积分、单位与坐标系契约 | 多仿真后端与飞控/被控对象解耦 | Phase 1 |
| Motor model | `RPM → thrust/torque`、一阶滞后、电池/饱和的最小模型 | 参数化旋翼效能、不同机架与故障分配 | Phase 1 → 3 |
| Mixer / allocator | 四旋翼 X 矩阵、限幅、饱和诊断 | geometry-independent control allocation、失效重分配、输出抽象 | Phase 1 → 3 |
| Controller | 级联 rate/attitude/position 基线与可观测日志 | 模块调度、参数管理、控制模式和安全限制 | Phase 1 → 3 |
| Estimator | 真值对照、噪声传感器、互补滤波与简化 EKF 实验 | EKF2 的多传感器融合、实例选择、重置与健康状态 | Phase 1 → 4 |
| Simulation | 可复现纯 Python 后端、PyBullet 适配、传感器注入 | SITL/HITL/SIH 的分层验证和锁步思想 | Phase 1 → 4 |

## ✅ 研究结论

- PX4 最值得学习的是系统分层：控制器只负责控制律，allocator 负责执行器效能，输出驱动负责物理通道。
- PX4 的复杂度主要来自产品化需求——多机架、多传感器、多飞行模式、故障与硬件支持；QuadControl Lab 不应在 Phase 0.5 直接复制这种复杂度。
- QuadControl Lab 的第一条闭环应只包含一个动力学后端、一个四旋翼矩阵、一个基线估计器和级联控制接口；完成可重复实验后再扩展 PX4 风格的健康状态和故障处理。

## 🔗 References

[^1]: PX4. “PX4-Autopilot repository, main branch snapshot.” https://github.com/PX4/PX4-Autopilot/tree/fe87271f9cb918b12adb8608372e53f8d3e074f0
[^2]: PX4. “PX4 Architecture.” https://docs.px4.io/v1.12/en/concept/architecture
[^3]: PX4. “Control Allocation (Mixing).” https://docs.px4.io/main/en/concept/control_allocation
[^4]: PX4. “Multicopter Controller Diagrams.” https://github.com/PX4/PX4-Autopilot/blob/fe87271f9cb918b12adb8608372e53f8d3e074f0/docs/en/flight_stack/controller_diagrams.md
[^5]: PX4. “Using PX4’s Navigation Filter (EKF2).” https://docs.px4.io/main/en/advanced_config/tuning_the_ecl_ekf.html
[^6]: PX4. “Simulation.” https://docs.px4.io/main/en/simulation/
[^7]: PX4. “Simulation in Hardware (SIH).” https://docs.px4.io/main/en/sim_sih/
[^8]: PX4. “Control allocator and multicopter actuator-effectiveness sources.” https://github.com/PX4/PX4-Autopilot/tree/fe87271f9cb918b12adb8608372e53f8d3e074f0/src/modules/control_allocator
[^9]: PX4. “EKF2 module sources.” https://github.com/PX4/PX4-Autopilot/tree/fe87271f9cb918b12adb8608372e53f8d3e074f0/src/modules/ekf2
