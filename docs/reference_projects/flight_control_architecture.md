# QuadControl Lab 统一飞控架构

*基于 PX4-Autopilot、gym-pybullet-drones 与 Crazyflie firmware 的 Phase 0.5 归纳；这是 QuadControl Lab 的研究边界草案，不是现阶段的功能实现。*

---

## 📋 设计目标

统一架构需要同时满足三件事：

1. 能在离线仿真中重复实验，并保留动力学、传感器、估计和控制之间的因果链。
2. 能把不同控制器和估计器作为可替换组件进行对比，而不修改仿真核心。
3. 未来可以向实时飞控迁移，保留 setpoint、状态、执行器和安全状态的明确接口。

三个参考项目的侧重点不同：PX4 擅长产品化的模块、消息总线和 control allocation；gym-pybullet-drones 擅长 Python 仿真环境、参数化模型和 RL 接口；Crazyflie 擅长资源受限设备上的实时循环、接口分离与安全 watchdog。[^1][^2][^3]

## 🧭 统一闭环图

下面的图只描述职责和数据流，不表示要复制任何项目的实现。实线是主要闭环数据，虚线是实验配置/可观测性辅助关系。

```mermaid
flowchart TB
    accTitle: QuadControl Lab 统一四旋翼飞控架构
    accDescr: 指令经过 setpoint 管理和级联控制器，进入执行器分配与电机模型，再驱动真实或仿真被控对象；被控对象产生传感器观测，经状态估计反馈给各级控制器，实验运行器和日志系统记录全过程。

    subgraph command_layer [指令与外环]
        command_source([📥 指令源])
        setpoint_manager[📋 Setpoint 管理]
        position_controller[⚙️ 位置控制器]
        attitude_setpoint[📐 姿态/推力目标]
        command_source --> setpoint_manager
        setpoint_manager --> position_controller
        position_controller --> attitude_setpoint
    end

    subgraph inner_layer [姿态与角速度内环]
        attitude_controller[⚙️ 姿态控制器]
        rate_setpoint[📐 角速度目标]
        rate_controller[⚙️ 角速度控制器]
        wrench_setpoint[📐 力矩/推力目标]
        attitude_setpoint --> attitude_controller
        attitude_controller --> rate_setpoint
        rate_setpoint --> rate_controller
        rate_controller --> wrench_setpoint
    end

    subgraph actuation_layer [执行器链路]
        allocator_mixer[🔧 Mixer / Allocator]
        motor_model[⚙️ 电机与电调模型]
        allocator_mixer --> motor_model
        wrench_setpoint --> allocator_mixer
    end

    subgraph plant_layer [被控对象与反馈]
        plant_dynamics[⚙️ 真实/仿真动力学]
        sensor_models[📥 传感器模型]
        state_estimator[🔍 状态估计器]
        motor_model --> plant_dynamics
        plant_dynamics --> sensor_models
        sensor_models --> state_estimator
        state_estimator --> position_controller
        state_estimator --> attitude_controller
        state_estimator --> rate_controller
    end

    subgraph experiment_layer [实验与可观测性]
        experiment_runner[🧪 实验运行器]
        log_data[(💾 日志与指标)]
        visualization[📊 可视化]
        experiment_runner -. 场景/参数 .-> command_source
        experiment_runner -. 模型配置 .-> plant_dynamics
        wrench_setpoint -. 控制记录 .-> log_data
        state_estimator -. 状态记录 .-> log_data
        plant_dynamics -. 真值记录 .-> log_data
        log_data --> visualization
    end

    classDef process fill:#e8f1ff,stroke:#2f5f9f,color:#102a43
    classDef feedback fill:#e9f8ef,stroke:#2f855a,color:#143d2b
    classDef interface fill:#fff4db,stroke:#b7791f,color:#4a2c00
    classDef model fill:#f3e8ff,stroke:#805ad5,color:#322056

    class command_source,setpoint_manager,experiment_runner interface
    class position_controller,attitude_controller,rate_controller,allocator_mixer process
    class attitude_setpoint,rate_setpoint,wrench_setpoint,state_estimator,sensor_models feedback
    class motor_model,plant_dynamics,log_data,visualization model
```

## 🧱 模块职责边界

| 层 | QuadControl Lab 统一职责 | 不能隐含在其中的内容 |
| --- | --- | --- |
| 指令与 setpoint | 把遥控、脚本、轨迹或 RL action 统一成带时间戳的目标 | 不直接写电机输出 |
| 外环控制 | 位置/速度误差到姿态、推力或加速度目标 | 不读取仿真器内部真值作为特殊旁路 |
| 内环控制 | 姿态与角速度稳定，输出机体 wrench | 不负责机架几何和电机排序 |
| Mixer / allocator | wrench 到执行器命令，处理旋向、限幅、饱和和故障标志 | 不实现 PID 或滤波器 |
| Motor model | 命令到 RPM/推力/反扭矩，包含可选滞后与电池因素 | 不修改控制器状态 |
| Dynamics | 推进刚体、重力、扰动、接触和姿态状态 | 不生成“完美估计状态”给控制器 |
| Sensor models | 从真值生成带噪、带延迟、可能失效的观测 | 不直接替代 estimator |
| Estimator | 从观测恢复控制器可用状态，并发布健康/重置信息 | 不偷偷访问 plant 真值 |
| Experiment / logging | 固定步长、随机种子、参数、指标、回放和可视化 | 不把实验脚本逻辑散落到模型内部 |

## 🎯 自研与参考边界

| 模块 | QuadControl Lab 自研优先级 | 未来参考对象 | 参考原因 |
| --- | --- | --- | --- |
| Dynamics | 高：先做可解释、可验证的六自由度模型 | gym 的显式动力学/PyBullet 后端；PX4 的多仿真路径 | 对照简化模型与物理后端 |
| Motor model | 高：明确命令、RPM、推力和反扭矩的单位 | gym 的 `KF/KM` 参数化；Crazyflie 的推力标定 | 建立模型—实机可校准链路 |
| Mixer / allocator | 高：四旋翼 X 基线、饱和诊断 | PX4 control allocation；Crazyflie power distribution | 从单机矩阵演进到通用分配 |
| Controller | 高：级联 PID 与可替换接口 | PX4 级联环路；Crazyflie controller interface | 兼顾可解释性与实时边界 |
| Estimator | 高：真值对照、互补滤波、简化 EKF | PX4 EKF2；Crazyflie complementary/Kalman/UKF | 研究传感器不确定性和健康状态 |
| Simulation | 高：统一 step/clock/backend 契约 | gym 环境层；PX4 SITL/HITL/SIH | 形成离线到实时的验证阶梯 |
| Setpoint / safety | 中高：时间戳、watchdog、模式、failsafe | Crazyflie commander/stabilizer；PX4 commander | 把安全行为从控制律中分离 |
| Logging / experiments | 高：数据格式、指标、配置和回放规范 | gym Logger；PX4 消息/日志思路 | 保证长期实验可比较、可追溯 |

这里的“参考”仅指模块职责、数据契约、测试策略和验证层级。QuadControl Lab 的参数、类名、实现和实验结论都应独立设计。

## 🛠️ 建议的演进顺序

### Phase 1：最小离线闭环

固定四旋翼 X 构型、单一刚体动力学、静态电机模型、简单传感器噪声、互补滤波和 rate/attitude PID。先证明单位、符号、坐标变换、悬停和基本姿态响应正确。

### Phase 2：可重复仿真实验

接入 PyBullet 后端，保持与纯动力学后端相同的状态/动作契约；增加实验配置、随机种子、日志、指标和回放。用真值状态与估计状态两种模式对照控制性能。

### Phase 3：估计与执行器研究

加入 IMU、气压计、磁力计、光流/视觉等传感器模型，比较互补滤波和 EKF；加入一阶电机响应、电池压降、执行器饱和和电机失效，并升级 allocator 接口。

### Phase 4：实时与硬件迁移准备

引入固定频率调度、时间戳与消息队列语义、watchdog、状态健康度和硬件抽象。此时再评估 PX4/Crazyflie 的实时边界，以及是否需要接入成熟飞控进行外部闭环验证。

## ✅ Phase 0.5 结论

- QuadControl Lab 的核心差异化应是“可解释、可重复、可替换”的实验链路，而不是立即追求成熟飞控的全部产品功能。
- 三个项目共同支持一条稳定的抽象：`setpoint → controller → allocator → motor/plant → sensors → estimator → feedback`。
- 当前只落盘架构研究文档，不新增飞控算法或复杂代码；下一阶段应先为上述接口写设计说明和最小测试，再实现任何控制律。

## 🔗 References

[^1]: PX4. “PX4-Autopilot.” https://github.com/PX4/PX4-Autopilot
[^2]: learnsyslab. “gym-pybullet-drones.” https://github.com/learnsyslab/gym-pybullet-drones
[^3]: Bitcraze. “crazyflie-firmware.” https://github.com/bitcraze/crazyflie-firmware
