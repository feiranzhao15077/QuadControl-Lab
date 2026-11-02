# 连续衔接覆盖与可选实时 Viewer

2026-11-02。扩展已有共线连续衔接实验的种子、布局和认证拒绝覆盖，并提供显式选择的
实时 Unity 入口。参考速度仍为 .15 m/s，原有控制、估计、净空、起降与制动门槛保留。

## 使用

```powershell
.\tools\run_live_mission_viewer.ps1 -RollingStraight
```

打开 `unity/QuadControlViewer/Assets/Scenes/Viewer.unity` 进入 Play Mode，点击
**Connect Python → Play**。新入口执行新的 Python 物理仿真，不依赖历史飞行回放。
首个真实 1 ms 状态保持暂停；Pause 停住仿真时钟，Reset 保留中断记录并创建新实验。

左侧显示 **COLLINEAR ROLLING / EXPERIMENTAL**，包括尝试次数、成功衔接次数和当前
参考类型。`ROLLING_SEGMENT` 表示正在执行连续接续的参考，`STOP_TO_STOP_SEGMENT`
表示执行保留停点的航段，`HOLD_OR_VERTICAL` 表示停留或起降阶段。计数来自 Python
导航器，并不表示候选轨迹数量或安全证书数量。相机按钮可切换到跟随视角。

该模式仅开放已有 L2 预设路线；自定义航点面板隐藏，Python 同时拒绝 `set_mission`
请求，包括尚未第一次 Play 时。要使用 1–4 点自定义任务，启动原入口即可：

```powershell
.\tools\run_live_mission_viewer.ps1 -ScreenedClearance
```

默认入口没有切换到实验规划器。连续衔接不是用户运行中切换的飞行模式，仍不处理
带速转弯、动态障碍、风场或 .5 m/s 飞行。界面只是显示与提交已有操作，物理状态、
时钟与反馈继续由 Python 拥有。Viewer 断连仍不等于主任务指令租约失效。

## 覆盖与复现

本轮在新协议 `configs/autonomy/rolling_coverage_v1.json` 中预声明四个案例：

| 案例 | 变化与判据 |
| --- | --- |
| L2 seed2、seed3 | 复用已有两个额外噪声种子，分别完成起降并至少提交一次连续衔接 |
| L1 layout | 复用已有七树稀疏布局，验证连续衔接不只适用于原十七树路线 |
| L2 denied | 仅拒绝可选延伸的空间认证；保留旧停点认证，完整物理摘要及姿态 CSV 须与原基线一致 |

认证拒绝通过显式实验适配器施加，没有向导航器传入真实障碍物地图，也没有免除任何
旧认证。拐角审计重新计算前段终止时间、转向前停留时长，并回查接受的估计速度。
成功衔接另从原始深度包和估计位姿重建证书，并独立核验完整多项式限值及 PVA 连续性。

```powershell
$env:OPENBLAS_NUM_THREADS='1'
$env:OMP_NUM_THREADS='1'
$env:MKL_NUM_THREADS='1'
.venv\Scripts\python.exe -m tools.accept_rolling_coverage --output-root <新的证据目录>
```

覆盖任务最多并行两个独立 Python 进程，各自一个 BLAS 线程、独立物理时钟与记录。
四项覆盖通过后，工具启动实际 Unity Editor 验收预设连续任务：首提交、服务端任务锁、
Play/Pause/Reset、跟随相机、衔接进度与完整降落。实际显示姿态和时间逐条关联已提交
状态，重置后的完整物理摘要须与上轮冻结连续任务相同。

可分阶段执行 `--coverage-only --output-root <目录>`，然后使用
`--viewer-only <该轮目录>`。后者要求覆盖结果通过且源码快照仍与当前代码一致。
每次 Viewer 调用创建独立子目录，失败记录保留。

新机器需要先重建两份历史原始记录（原停点 L2 和上轮连续 L2），再按新路径预声明
协议。机读摘要保留本机原始路径，不将它们当作 GitHub 数据下载地址。

原有共线算法见[首轮实验](rolling_forest_delivery.md)。设计沿用
[EGO-Planner 的当前轨迹状态重规划接口思路](https://github.com/ZJU-FAST-Lab/ego-planner/blob/master/src/planner/plan_manage/src/ego_replan_fsm.cpp)，
仿真与显示仍采用独立时钟职责，参考 [PX4 仿真说明](https://docs.px4.io/main/en/simulation/)。
这些是架构参考，本轮没有引入外部飞控、优化器或学习模型。

## 固定覆盖结果

四项正式任务各执行一次，均完成起降，840794 个物理步全部保留并通过摘要、任务、
起飞、估计门槛与连续净空记录复核。58 项相关 Python 测试通过，C# 源码/API 编译与
旧 501 帧、6 轴合约检查通过；新增连续模式的计数、速度和权限字段拒绝检查也通过。

| 案例 | 仿真时长 s | 衔接数 | 验证转弯停点数 | 最大跟踪误差 m |
| --- | ---: | ---: | ---: | ---: |
| L2 seed2 | 200.601 | 9 | 4 | .04270 |
| L2 seed3 | 198.351 | 9 | 4 | .04705 |
| L1 layout | 185.991 | 4 | 4 | .04001 |
| L2 denied | 255.851 | 0 | 4 | .04937 |

全部转弯记录满足原有至少 3 s 停留及接受估计速度 ≤ .02 m/s 的要求。拒绝案例有
12 次延伸尝试、0 次提交，完整状态摘要与姿态 CSV 字节均与原 .15 m/s 停点基线一致。
全组最大物理速度 .17834 m/s 以下，最小连续表面净空下界 1.29975 m 以上；未放宽
原有 .25 m/s 物理速度、.10 m 跟踪和 .25 m 净空门槛。成功衔接证书均从深度包重建。

本机整轮目录：
`C:\Users\15077\.codex\artifacts\quadcontrol-rolling-coverage\coverage-343a34ffdded4247b4103380a0134218`。

## 实际实时 Editor 结果

一次实际 Unity 6000.3.15f1 验收通过。真实按钮操作验证首提交暂停、Play/Pause、Reset，
并绕过禁用界面直接发送请求，确认 Python 在首次 Play 前也拒绝实验模式的自定义任务。
重置后的新飞行完成 9 次连续衔接，201.551 s 降落停机；完整 201551 条姿态 CSV 与上轮
冻结连续任务逐字节一致，状态摘要为
`cc6e755cb062910cedd0148832a3f97335a642e56cd8dc1710d2d13df73b9d19`。

10113 个实际显示状态分别关联各自 run 的已提交记录；新飞行的衔接/尝试计数逐条与
物理事件一致。最大显示位置误差 2.67e-7 m 以下，姿态误差 1.04e-9 rad 以下，时间序列化
误差 2.85e-14 s 以下。Player 帧数持续递增，暂停时物理索引保持；应用错误列表为空。
源码归档与审计时工作区逐文件一致。

已检查首次暂停与连续衔接的实际截图。跟随相机正常，但部分树冠仍会遮挡画面，本轮
没有加入相机避障或场景美化。完整截图、控制与传感器日志保留于该轮 `viewer-*` 子目录；
跨机器摘要见 [rolling_coverage_summary.json](../../results/autonomy/rolling_coverage_summary.json)。
四个覆盖任务、一次 Editor 调用均直接通过，无物理重试或审计修复。
