# gym-pybullet-drones 架构调研

*面向 QuadControl Lab Phase 0.5 的仿真与控制接口学习笔记；只总结公开架构，不复制源代码。*

---

## 📋 调研基线

本文以当前维护的 `main` 分支为主。GitHub API 在本次调研中将用户常称的 `utiasDSL/gym-pybullet-drones` 解析到 `learnsyslab/gym-pybullet-drones`；`main` 快照提交为 `7ebad1ecabd28a7000add2d05f888aa2e837c2cc`。仓库 README 同时说明，`master` 是最初论文/发布代码的最终分支，而 `main` 是当前的精简维护版本；这一区别需要在复现实验时记录。[^1][^2]

| 维度 | 观察结果 |
| --- | --- |
| 系统定位 | 基于 PyBullet 的四旋翼 Gymnasium 环境、控制器和强化学习实验框架 |
| 运行组织 | `BaseAviary` 管理仿真步进、状态和物理选项；控制器以 Python 类形式接入 |
| 当前依赖特征 | Gymnasium、PyBullet、Stable-Baselines3，以及可选控制工具链 |
| 四旋翼关注入口 | `envs/BaseAviary.py`、`envs/BaseRLAviary.py`、`control/DSLPIDControl.py`、`assets/*.urdf` |

## 🗂️ 目录结构

当前 `main` 分支的目录边界很小，便于把仿真环境、控制器和实验脚本放在同一个 Python 包中。[^1][^3]

```text
gym-pybullet-drones/
├── gym_pybullet_drones/
│   ├── assets/                   # 无人机、障碍物与环境 URDF
│   ├── control/
│   │   ├── BaseControl.py        # 控制器公共接口
│   │   ├── DSLPIDControl.py      # 级联位置/姿态 PID
│   │   ├── MRACControl.py        # 模型参考自适应控制
│   │   └── CTBRControl.py        # 集体推力/机体角速度接口
│   ├── envs/
│   │   ├── BaseAviary.py         # 仿真核心与物理步进
│   │   ├── BaseRLAviary.py       # RL 动作/观测封装
│   │   ├── CtrlAviary.py         # 直接控制环境
│   │   ├── HoverAviary.py        # 悬停任务
│   │   ├── VelocityAviary.py     # 速度控制任务
│   │   └── MultiHoverAviary.py   # 多机悬停任务
│   ├── examples/                 # PID、MRAC、RL 与多机实验入口
│   └── utils/                    # 日志、枚举、通用工具
├── tests/                        # 测试
├── pyproject.toml                # 包元数据与依赖
└── README.md
```

这个项目的结构是“环境优先”而不是“飞控固件优先”：环境负责时间推进、状态观测和奖励，控制器作为动作产生器插入环境；它没有 PX4/Crazyflie 那样的板级驱动、消息总线或完整机载估计器。

## ⚙️ 核心模块

### Dynamics

`BaseAviary` 同时提供两条动力学路径。PyBullet 路径将旋翼推力/反扭矩作为外力和外力矩施加到刚体；显式 `DYN` 路径则在环境侧进行简化的平移动力学、姿态运动学和角速度积分。环境还可以叠加地面效应、空气阻力和下洗效应。物理模式通过枚举选择，控制频率与 PyBullet 物理频率要求保持整数步关系。[^4]

这使它非常适合 QuadControl Lab 做“同一控制器对比不同动力学后端”的实验。需要注意的是，显式动力学是研究型简化模型，不应默认等价于 PyBullet 的完整刚体接触解算；两者必须用同一坐标系、单位和状态接口进行对照。

### Motor model

无人机 URDF 参数集中提供质量、惯量、臂长、最大转速、推力系数 `KF`、反扭矩系数 `KM` 等信息。核心旋翼模型近似为推力与转速平方成正比，反扭矩也由转速平方产生；对 Crazyflie 模型，控制类还包含 PWM 与 RPM 之间的线性换算和限幅。环境核心没有内置完整的 ESC、电池、电机一阶滞后或饱和恢复模型，因此这部分应视为“静态执行器模型”。[^4][^5][^8]

QuadControl Lab 可以先自研独立 `motor model`：输入归一化命令或 PWM，输出 RPM/推力/反扭矩，并可选叠加一阶滞后、电池电压和噪声。将参数放在模型对象而不是控制器里，有利于进行参数扫描和系统辨识。

### Mixer

该项目没有一个独立、通用的 allocator 服务。`DSLPIDControl`、`MRACControl` 等控制类在内部把总推力和滚转/俯仰/偏航控制量映射到四个电机的 PWM/RPM，矩阵与机型绑定。这个做法简单直接，适合单一 CF2X/CF2P 机型的教学实验，但扩展到不同旋向、旋翼数量或电机故障时会产生耦合。[^5]

QuadControl Lab Phase 1 可采用相同的最小矩阵作为基线，但应把矩阵封装为独立接口，输入统一的机体 wrench，输出带有电机顺序、旋向、限幅和饱和诊断的 actuator command。未来再参考 PX4 的几何无关 control allocation。

### Controller

`BaseControl` 规定控制器计算接口；`DSLPIDControl` 代表一个位置外环加姿态内环的级联 PID，`MRACControl` 提供模型参考自适应方案，`CTBRControl` 则面向集体推力/机体角速度形式的高层接口。控制器由环境或示例显式调用，而不是由一个机载实时调度器统一调度。[^5][^6]

这种“控制器即 Python 对象”的形式很适合 QuadControl Lab 做算法实验：可以把每个控制律作为可替换组件，统一接收估计状态和 setpoint，统一返回 wrench。工程上仍应补充采样时间、状态时间戳、控制模式和失效行为，避免把示例脚本的调用顺序误当成飞控架构。

### Estimator

gym-pybullet-drones 默认不模拟机载传感器到估计器的完整链路。`BaseAviary` 可以直接提供 PyBullet/显式动力学的运动学真值，也可以提供相机图像、深度等观测；控制器通常直接使用环境状态。因此在模块映射中，estimator 不是该项目的现成核心，而是 QuadControl Lab 需要主动补上的实验层。[^4][^6]

这既是限制也是机会：QuadControl Lab 可以显式插入 IMU、气压计、磁力计、光流、测距和视觉噪声模型，再把带延迟和不确定性的观测交给互补滤波或 EKF。这样才能研究估计误差如何影响控制，而不把仿真真值误认为飞控可用状态。

### Simulation

`BaseAviary` 是整个项目的仿真核心，负责连接 PyBullet、加载 URDF、解析物理参数、计算悬停/最大推力、推进物理步、保存运动学状态以及生成 observation/reward/info。`CtrlAviary` 更接近直接控制实验；`BaseRLAviary` 在其上增加动作/观测类型、单机/多机和 Gymnasium/RL 约定。[^4][^6][^7]

环境支持 RPM、PID、速度等动作语义，也支持运动学、RGB、深度和组合观测。这样的枚举化接口适合实验矩阵，但 QuadControl Lab 应把“控制输入是什么”和“仿真器如何推进”分开，避免环境为了兼容不同任务而承载过多隐含逻辑。

## 🔄 典型数据链路

```text
Gymnasium action / 控制器输出
              ↓
      BaseRLAviary / CtrlAviary
              ↓
       RPM 或电机命令
              ↓
   PyBullet 物理 或显式 DYN
              ↓
       状态真值/视觉观测
              ↓
 observation、reward、日志
```

与成熟飞控相比，链路中缺少“传感器模型 → estimator → 状态反馈”这一层；这正是 QuadControl Lab 后续研究价值最大的补充点。

## 🎯 QuadControl Lab 适配建议

| 模块 | 适合自研的部分 | 可参考成熟项目的部分 | 边界判断 |
| --- | --- | --- | --- |
| Dynamics | 纯 Python 六自由度模型、固定步长、扰动与可重复性 | `BaseAviary` 的后端接口、物理模式和 PyBullet 适配 | 自研模型，参考接口 |
| Motor model | 一阶响应、电池、噪声、参数辨识 | URDF 参数集中管理、`KF/KM` 约定 | 自研物理，参考参数化 |
| Mixer | 独立四旋翼矩阵、通道顺序、饱和诊断 | 直接控制类的最小调用方式；PX4 的通用分配思想 | 自研边界 |
| Controller | 位置/姿态/角速度基线、统一输入输出契约 | `BaseControl` 的可替换控制器接口、PID/MRAC 实验组织 | 自研控制律 |
| Estimator | 传感器注入、互补滤波、EKF 对比实验 | 该项目的真值与视觉观测接口 | QuadControl Lab 必须补齐 |
| Simulation | 后端抽象、随机种子、场景配置、实验复现 | Gymnasium 环境 API、多机环境继承、动作/观测枚举 | 参考较多 |
| Experiments / logging | 统一实验清单、指标、数据格式和回放 | `examples/` 与 `Logger` 的轻量工作流 | 自研规范 |

## ✅ 研究结论

- gym-pybullet-drones 的最大价值是把“四旋翼模型、仿真步进、控制器、RL 环境”压缩成易于试验的 Python 接口。
- 它不是完整飞控固件：默认真值观测、缺少机载 estimator、控制器调用依赖环境，不能直接作为硬件飞控架构。
- QuadControl Lab 应借鉴其 URDF 参数化、后端选择、动作/观测抽象和多机环境组织；动力学契约、传感器/估计器、通用 allocator 与实验追踪需要自研。

## 🔗 References

[^1]: learnsyslab. “gym-pybullet-drones repository, main branch snapshot.” https://github.com/learnsyslab/gym-pybullet-drones/tree/7ebad1ecabd28a7000add2d05f888aa2e837c2cc
[^2]: learnsyslab. “Repository README and branch lineage.” https://github.com/learnsyslab/gym-pybullet-drones/blob/51caae3210ade52de96f3cef9c9d4e5f331576d4/README.md
[^3]: learnsyslab. “Package metadata and dependencies.” https://github.com/learnsyslab/gym-pybullet-drones/blob/7ebad1ecabd28a7000add2d05f888aa2e837c2cc/pyproject.toml
[^4]: learnsyslab. “BaseAviary.” https://github.com/learnsyslab/gym-pybullet-drones/blob/main/gym_pybullet_drones/envs/BaseAviary.py
[^5]: learnsyslab. “DSLPIDControl.” https://github.com/learnsyslab/gym-pybullet-drones/blob/main/gym_pybullet_drones/control/DSLPIDControl.py
[^6]: learnsyslab. “BaseRLAviary.” https://github.com/learnsyslab/gym-pybullet-drones/blob/main/gym_pybullet_drones/envs/BaseRLAviary.py
[^7]: learnsyslab. “CtrlAviary.” https://github.com/learnsyslab/gym-pybullet-drones/blob/main/gym_pybullet_drones/envs/CtrlAviary.py
[^8]: learnsyslab. “CF2X asset and URDF parameters.” https://github.com/learnsyslab/gym-pybullet-drones/blob/main/gym_pybullet_drones/assets/cf2x.urdf
