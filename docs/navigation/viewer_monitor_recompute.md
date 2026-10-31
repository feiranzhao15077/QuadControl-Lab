# Viewer 记录飞行监测复算

本模式读取已有正式 Python 仿真的原始传感器记录，独立运行 V5 航向监测器。
Unity 飞机始终显示原始 `trajectory.csv` 中已提交的物理姿态；按钮只请求重建
监测记录。界面明确显示 `RECORDED FLIGHT / MONITOR RECOMPUTE`。

## 启动与操作

在仓库根目录运行：

```powershell
.\tools\run_monitor_viewer.ps1
```

默认选择此前 `short_no_request` 正式飞行。如果本机没有该记录，请指定另一份
完整记录（同目录需有 `manifest.json`、`estimation.jsonl`、`heading-reference.jsonl`）：

```powershell
.\tools\run_monitor_viewer.ps1 -Source 'C:\flight\trajectory.csv'
```

打开 `unity/QuadControlViewer` 的 `Assets/Scenes/Viewer.unity`，进入 Play Mode，
点 **Connect Python**（默认端口 5057），然后点 **Play**。源文件保持只读。
脚本为本次 Python 进程及子进程设置单线程 BLAS，退出后恢复终端原有环境变量。

监测面板显示当前可用性、记录身份、最近接收窗口和重建进度。位置观测缺失后，
监测器保持锁定；位置返回只会提供 **Rebuild monitor** 操作，仍需显式点击。
请求在下一个同步传感器边界重新检查准入条件。收到排队 ACK 不代表重建已通过。

新记录清空旧窗口，显示剩余采样时间；完整积累新的 20 秒传感器数据，且计算结果
通过原有 V5 检查后，才显示新记录已检查。每个会话最多接受一次重建。暂停、断连、
过期显示、辅助观测不完整、工作进程繁忙及只读历史回放均不能发起该操作。
**Reset run** 会创建独立会话并从头播放记录；它不会改写原始飞行。

`-PlaybackRate` 可在 0.25 到 4 之间改变记录播放速度，默认 1。计算结果仍遵守
原有 4 秒记录时间有效期；加速可能使结果到达时已过期，面板会如实显示不可用。
普通 `run_viewer.ps1 -Source ...` 仅展示原有监测日志，不提供重建权限。
旧版不含监测字段的回放继续可用，面板显示未连接监测。

## 数据与边界

复算只向监测器输入记录中的 IMU、位置、主航向和独立航向参考；不读取其中的估计
状态或审计真值作为监测输入。记录中原主估计器已完成且终态 READY 是加载前提，
本模式没有运行新的主估计器、控制器或飞行器动力学。

每次会话写入新的 `results/autonomy/viewer/viewer-*` 目录，包含请求 ACK、监测事件、
参考记录、显示姿态、实际源码快照及输入文件 SHA-256。结束时记录原文件摘要是否
保持一致，以及数学进程、日志进程和线程是否回收、日志是否排空。

这项功能用于操作和观察已有仿真记录中的监测重建，不提供主飞行恢复、认证恢复、
真实 GPS 接入、实飞或实时性能保证。验收结果见
`results/autonomy/viewer_monitor_recompute_summary.json`。

## 本轮验收

43 项相关 Python 测试通过（其中新增 14 项），Ruff 通过；C# 合约检查通过原有
501 帧和 6 组坐标轴案例。Unity 6000.3.15f1 实际 Play Mode 验证了离线禁用、
连接后的模式提示、正常可用、位置缺失后显式操作、新记录预热、窗口通过和断连。
验收通过 UI Toolkit 按钮提交事件触发真实请求，并检查实际 Player 帧持续推进。

1 倍速会话的请求在 63.14 s 排队，63.20 s 经拥有者准入后开始新记录；
独立窗口 [63.20, 83.20] 的结果在 86.06 s 接收，此前新记录不可用。完整显示日志
6726 个样本的索引、时间、位置、速度、姿态及角速度与原始回放源逐值相同。
四份输入文件 SHA-256 保持不变，736/736 条日志确认写入，最大积压 3/64，
数学/日志进程及相关接收/发送线程均已回收。截图和逐阶段界面证据保留在结果索引中。

首次 UI 启动发现 Unity `JsonUtility` 会为缺失的嵌套字段创建空对象，导致旧回放
被拒绝；已增加显式 `heading_monitor_valid` 标记，并保留失败日志与恢复场景。
第二次 2 倍速尝试的八个计算结果全部超过原有 4 秒记录时间有效期，验收未通过；
失败记录保持不变。后续默认 1 倍速完成上述验收，没有调整数值门限或结果时效。

运行 Editor 验收时，先用端口 5067 启动暂停的 1 倍速复算源，再向 Unity 传入：

```text
-executeMethod QuadControl.Viewer.Editor.ViewerMonitorAcceptance.Run
-quadMonitorAcceptance <新的证据目录> -quadMonitorPort 5067
```

证据目录保存六张截图、六份界面/源帧快照与最终 `unity-monitor-verdict.json`。
这是开发验收，结果依赖所选记录、可用桌面和本机计算能力。
