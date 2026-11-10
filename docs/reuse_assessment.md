# 现有基础复用核对

_2026-11-10 · 已建立独立工作树并开始真实闭环仿真_

## 📋 工作区与代码位置

当前聊天工作区是 `E:\Quadcontrol`。其中 `QuadControl-Lab` 是旧仓库，按用户要求未在其中开发。实际代码来自 `E:\deepseekworks\QuadControl-Lab-v2-autonomy` 的 `77bd8a32babe648561d2d92be6fe3990ae521d0d`。

复用代码位于独立工作树 `E:\Quadcontrol\research\tail_auxiliary_rotor\quadcontrol_worktree`，分支 `research/tail-aux-maneuver`。原自主穿林工作树保持原分支。研究目录自身的Git管理配置、数据和报告；嵌套工作树已加入忽略，两个仓库分别保存提交。

## ⚙️ 已实际调用的模块

| 原模块 | 用途 | 本轮处理 |
|---|---|---|
| `core/params/loader.py` 与 `configs/quad_params.yaml` | 加载同一质量、惯量、桨系数、转速及控制参数 | 原样复用，快照到每批结果 |
| `core/state/state.py`、`quaternion.py` | 13维状态、ENU/FLU坐标、四元数与旋转 | 原样复用 |
| `core/dynamics/rigid_body.py` | 六自由度Newton–Euler与四元数动力学 | 由现有动力学聚合层调用，不重写方程 |
| `controllers/attitude/controller.py` | 四元数姿态反馈、角速度和角加速度前馈 | 原样复用 |
| `controllers/rate/controller.py` | 速率PID、陀螺补偿及分配短缺反馈 | 原样复用 |
| `controllers/pipeline.py`、`reference.py` | 姿态/速率接口与反馈时序 | 原样复用 |
| `controllers/position/controller.py`、`channels.py` | 悬停、预加速及恢复位置控制 | 原样复用原增益与外环推力限制 |
| `core/mixer/allocation.py`、`geometry.py` | 原X型几何、混控矩阵、SA-3分配与显式失败结果 | 原样复用 |
| `simulation/motors/model.py`、`core/motor/propeller.py` | 电机转速一阶滞后及实际推力/反扭矩 | 原样复用；滞后时间为独立研究输入 |
| `simulation/dynamics/model.py`、`runner/assembly.py` | 电机、气动力与原动力学的连接 | 原样复用 |
| `simulation/integrator/model.py` | 正式RK4积分器与四元数归一化 | 原样复用 |
| `simulation/clock.py` | Python步数与物理时间 | 原样复用 |

原姿态环中的30°设置限制反馈误差产生的修正量；它不是“机体绝不能超过30°”的绝对姿态限制。连续大角度参考及前馈可经现有接口输入。因此没有为了翻转而改写姿态环或修改原控制参数。

## 🔧 新增的必要实验层

新增 `experiments/tail_auxiliary/maneuver_baseline.py`，只承担：

- 分阶段生成连续的0→180→360°参考、角速度及角加速度，插入真实计时的倒置段
- 调用现有位置环完成悬停、预加速和动作后恢复
- 根据同一混控矩阵计算满足当前力矩的非负推力区间，协调总推力；必要缩放有记录并反馈给速率环
- 提供显式假设的阻力、角阻尼和扰动力矩，记录状态、参考、实际/命令推力和功率代理
- 按运行前配置评判倒置跟踪、恢复、速度、角速度和高度损失

原 `V1ClosedLoopRunner` 只接受整段固定姿态和固定总推力，不适合直接编排本次多阶段机动；本轮复用其下层物理、积分与控制接口。原穿林任务的规划器、森林地图、任务安全证书不适用于这个无障碍机动实验，未把它们的验收结论移用过来。

Unity仍可在后续复用作数据展示，但本轮没有接入机动回放。当前图表直接读取Python保存的物理轨迹。

## 🔬 研究边界

本轮建立的是原四旋翼可执行的闭环基准。没有尾桨，也没有主动伸缩折叠的多体动力学。无需从零搭物理平台，但大角度参考、阶段协调及研究验收是原穿林项目没有提供的内容，需要新增。

后续可在这套相同物理和控制链路上接入尾桨，保持任务、供电约束与对照指标一致。当前控制方式与预加速时序尚未做最优搜索，不能称为原四旋翼最佳机动能力。
