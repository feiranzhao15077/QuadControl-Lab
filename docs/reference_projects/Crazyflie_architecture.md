# Crazyflie firmware 架构调研

*面向 QuadControl Lab Phase 0.5 的轻量级嵌入式飞控架构学习笔记；只总结模块职责，不复制固件代码。*

---

## 📋 调研基线

本文以 Bitcraze 官方 `crazyflie-firmware` 仓库 `master` 分支在 2026-09-17 的快照为基线：提交 `535ae54ce622a4160e2f89595fad05c344a5d655`。Crazyflie 固件面向资源受限的真实飞行器，重点是实时稳定、传感器融合、硬件驱动和可替换控制器。[^1]

| 维度 | 观察结果 |
| --- | --- |
| 系统定位 | 面向 Crazyflie 硬件的嵌入式飞行控制固件 |
| 运行组织 | `stabilizer` 协调状态、setpoint、控制器与电机输出；底层由 drivers/hal 支撑 |
| 控制入口 | `src/modules/interface/controller` 与 `src/modules/src/controller` |
| 估计入口 | `src/modules/interface/estimator`、`estimator`、`kalman_core` |
| 执行器入口 | `power_distribution_quadrotor.c` 与硬件 PWM/电机驱动 |

## 🗂️ 目录结构

Crazyflie 采用“接口头文件与实现分离”的嵌入式组织方式。公共接口集中在 `src/modules/interface`，具体实现集中在 `src/modules/src`，硬件相关内容则由 `drivers`、`hal`、`platform` 等目录承载。[^1][^2]

```text
crazyflie-firmware/
├── src/
│   ├── drivers/                  # IMU、无线、电源与外设驱动
│   ├── hal/                      # 硬件抽象层
│   ├── platform/                 # 芯片/平台相关支持
│   ├── deck/                     # 扩展 deck 支持
│   ├── lib/                      # 通用库
│   ├── init/                     # 启动与初始化
│   └── modules/
│       ├── interface/
│       │   ├── controller/       # 控制器接口和多种控制器声明
│       │   ├── estimator/        # 估计器接口和实现声明
│       │   ├── kalman_core/      # Kalman 核心与测量模型接口
│       │   ├── stabilizer.h      # 稳定器协调接口
│       │   ├── stabilizer_types.h # 状态、setpoint、控制量类型
│       │   └── power_distribution.h
│       └── src/
│           ├── controller/       # PID、Mellinger、INDI 等实现
│           ├── estimator/        # complementary、Kalman、UKF 实现
│           ├── kalman_core/      # 滤波核心与传感器测量模型
│           ├── stabilizer.c      # 高频稳定器主循环
│           └── power_distribution_quadrotor.c
├── configs/ examples/            # 构建配置与示例
├── docs/                         # 功能区文档
├── test/ test_python/            # 固件与 Python 测试
├── bindings/                     # 可选语言绑定
└── vendor/ tools/ scripts/       # 第三方组件与工程工具
```

与 PX4 相比，Crazyflie 的层次更贴近单一硬件平台；与 gym-pybullet-drones 相比，它有明确的实时循环、硬件抽象和机载安全行为，但固件仓库不负责完整的外部刚体仿真。

## ⚙️ 核心模块

### Dynamics

Crazyflie firmware 不是动力学仿真器。固件中的“动力学”主要以控制器假设、推力/转速标定和姿态/位置响应约束的形式出现；真实刚体动力学由飞行器硬件承担。仓库提供 PWM 到推力关系、系统辨识和电池补偿方面的文档，但没有与 gym `BaseAviary` 对等的完整六自由度仿真模块。[^6]

这对 QuadControl Lab 的启示很明确：动力学模型应放在 `dynamics/` 和 `simulation/`，不能把 Crazyflie 的实时控制循环误当作仿真层。Crazyflie 更适合作为“控制数据接口、调度和资源约束”的参考。

### Motor model 与 power distribution

控制器输出 roll、pitch、yaw 和 thrust 形式的控制量，默认四旋翼 power distribution 模块将其转换为四个电机的功率/PWM 命令，再交给硬件驱动。电机数量、混控符号、输出顺序和校准是明确的执行器边界；推力—PWM—转速关系需要通过硬件测量和系统辨识获得。[^6][^7][^8]

因此 Crazyflie 展现的是“控制量到真实电机通道”的轻量路径，而不是一个可替换的电机物理仿真模型。QuadControl Lab 可自研带一阶响应、电池电压和噪声的 motor model，同时参考其 power distribution 的接口简洁性与电机安全检查。

### Mixer

在 Crazyflie 中，mixer 的职责主要由 `power_distribution_quadrotor.c` 承担：把机体控制量分配到四个旋翼通道。它与具体飞行器和硬件输出紧密相关，强调低延迟、可预测和资源开销小，而不是 PX4 control allocation 那种面向多构型、故障优化的通用求解器。[^7]

QuadControl Lab Phase 1 可以先使用一个显式四旋翼矩阵，借鉴“分配模块独立于控制器”的边界；随后再增加限幅顺序、饱和反馈、旋向配置和电机故障实验。Crazyflie 的简单性适合基线，不应成为未来通用 allocator 的最终形态。

### Controller

官方控制器文档描述了典型级联链路：估计器提供状态，外层位置/速度控制产生姿态或推力目标，姿态环再进入姿态率内环，低层输出交给 power distribution。固件支持可替换的 cascaded PID，并提供 Mellinger、INDI 等控制器；当前源码还按接口/实现分别组织 Brescianini、Lee 等控制器。不同环路可以按不同频率运行，内层稳定环通常更快。[^3][^4]

这种设计对 QuadControl Lab 的价值是：控制器接口应以 `state + setpoint + dt → control` 为核心，而不是把传感器读取、模式判断和电机写入全部塞进控制律。Crazyflie 还提醒我们，实时系统中必须明确计算预算、更新频率、数据生命周期和降级行为。

### Estimator

Crazyflie 的估计器接口支持 complementary、Kalman/EKF 和 UKF 等路径。默认互补滤波通常使用陀螺仪与加速度计估计姿态，并可结合高度传感器；Kalman 路径在 `kalman_core` 中组织状态传播、传感器测量模型和估计器监督，可接入光流、定位、测距等扩展 deck。估计器还需要处理边界异常和状态重置。[^4][^9]

相比 PX4 EKF2，Crazyflie 的估计器更强调轻量和平台适配；相比 gym，它真正体现了机载“传感器 → 状态”的不确定性。QuadControl Lab 应先以互补滤波建立可验证基线，再将传感器模型、延迟、失效和滤波器状态作为实验变量。

### Simulation

固件仓库的主要执行对象是真实 Crazyflie，而不是外部物理世界。`test/`、`test_python/`、`bindings/` 和控制/估计器模块接口可以支持单元测试、算法验证或绑定调用，但完整的重力、碰撞、气动和电机动力学应由独立仿真平台提供。[^1][^10]

这意味着 QuadControl Lab 不应强行把 Crazyflie 的目录照搬为仿真项目；应借鉴它的实时边界，然后让 `simulation/` 提供可替换后端，让 `tests/` 同时覆盖数值模型和控制接口。

### Setpoint、stabilizer 与安全

Crazyflie 的架构价值还在于控制链路外围：commander 负责多来源 setpoint，`stabilizer` 负责按固定节拍运行估计与控制，watchdog 监测 setpoint 是否持续更新；当输入过期时，系统会逐步稳定并执行电机关闭等安全动作。[^5]

QuadControl Lab 即使在纯仿真阶段，也应保留 setpoint 时间戳、超时、控制模式和 failsafe 状态。这样后续从实验脚本迁移到实时循环时，接口无需重写。

## 🔄 典型数据链路

```text
遥控/高层规划/扩展模块
          ↓
       commander
          ↓
       setpoint
          ↓
 sensors → estimator → stabilizer/controller
                              ↓
                roll/pitch/yaw/thrust
                              ↓
              power distribution
                              ↓
                     四个电机 PWM
```

其中 `stabilizer` 是执行节拍与模块协同的关键，不等同于某一个具体控制律；controller、estimator、power distribution 各自通过公共类型和接口连接。

## 🎯 QuadControl Lab 适配建议

| 模块 | 适合 QuadControl Lab 自研的部分 | 可参考 Crazyflie 的部分 | 建议阶段 |
| --- | --- | --- | --- |
| Dynamics | 六自由度模型、积分器、外扰与传感器真值 | 不将动力学塞进控制器；保持平台无关 | Phase 1 |
| Motor model | RPM/PWM/推力关系、一阶滞后、电池补偿 | 推力标定、系统辨识、执行器输出边界 | Phase 1 → 3 |
| Mixer | 可配置四旋翼矩阵、饱和与故障实验 | 简洁的 control-to-motor 接口 | Phase 1 |
| Controller | 级联 PID 与替换式控制器接口 | interface/src 分离、实时 `dt` 和资源约束 | Phase 1 → 3 |
| Estimator | 互补滤波、EKF、传感器失效实验 | 轻量估计器、测量模型、状态监督 | Phase 1 → 4 |
| Simulation | Python/PyBullet 后端与实时/离线模式 | 将控制器与硬件驱动隔离 | Phase 1 → 3 |
| Setpoint / safety | 时间戳、watchdog、模式和 failsafe 状态 | commander → setpoint → stabilizer 的职责边界 | Phase 1 → 3 |

## ✅ 研究结论

- Crazyflie 最值得学习的是“少而清晰”的实时边界：状态、setpoint、控制量和电机输出都有明确接口。
- 它的 mixer/power distribution 是特定四旋翼硬件的高效基线；要支持多构型和故障分配，QuadControl Lab 仍应设计更通用的 allocator。
- 估计器、控制器与实时节拍是可以自研且适合实验的核心；硬件驱动、内存/CPU 约束、watchdog 和系统辨识则应作为未来接近真实飞控时的参考项。

## 🔗 References

[^1]: Bitcraze. “crazyflie-firmware repository, master branch snapshot.” https://github.com/bitcraze/crazyflie-firmware/tree/535ae54ce622a4160e2f89595fad05c344a5d655
[^2]: Bitcraze. “Firmware functional areas.” https://github.com/bitcraze/crazyflie-firmware/tree/master/docs/functional-areas
[^3]: Bitcraze. “Controllers.” https://github.com/bitcraze/crazyflie-firmware/blob/master/docs/functional-areas/sensor-to-control/controllers.md
[^4]: Bitcraze. “State estimators.” https://github.com/bitcraze/crazyflie-firmware/blob/master/docs/functional-areas/sensor-to-control/state_estimators.md
[^5]: Bitcraze. “Commanders and setpoints.” https://github.com/bitcraze/crazyflie-firmware/blob/535ae54ce622a4160e2f89595fad05c344a5d655/docs/functional-areas/sensor-to-control/commanders_setpoints.md
[^6]: Bitcraze. “From PWM to thrust.” https://github.com/bitcraze/crazyflie-firmware/blob/abab5825219eba4877e6e948618dad9af8f9c80c0/docs/functional-areas/pwm-to-thrust.md
[^7]: Bitcraze. “Quadrotor power distribution.” https://github.com/bitcraze/crazyflie-firmware/blob/535ae54ce622a4160e2f89595fad05c344a5d655/src/modules/src/power_distribution_quadrotor.c
[^8]: Bitcraze. “Stabilizer types and control data interfaces.” https://github.com/bitcraze/crazyflie-firmware/blob/535ae54ce622a4160e2f89595fad05c344a5d655/src/modules/interface/stabilizer_types.h
[^9]: Bitcraze. “Estimator interfaces and implementations.” https://github.com/bitcraze/crazyflie-firmware/tree/535ae54ce622a4160e2f89595fad05c344a5d655/src/modules
[^10]: Bitcraze. “Firmware bindings.” https://github.com/bitcraze/crazyflie-firmware/blob/535ae54ce622a4160e2f89595fad05c344a5d655/bindings/cffirmware.i
