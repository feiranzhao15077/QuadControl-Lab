# M2 实际 Unity 曲线闭环

## 启动

在开发仓库运行以下命令，然后打开 Unity 项目的 `Assets/Scenes/Viewer.unity`。进入 Play Mode，点击 **Connect Python → Play**。首次连接显示真实的第一个 1 ms 提交，处于暂停状态。

```powershell
.\tools\run_live_mission_viewer.ps1 -RollingCurve
```

曲线模式默认跟随相机，仅接受固定 L2 预设任务。使用 **Follow / overview** 可切换视角。相机按水平运动方向平滑跟随，利用 Unity 显示端的树体包围盒收近视角，以减少遮挡。Python 继续拥有物理、仿真时钟、估计反馈和观测地图规划。原默认入口继续提供运行前自定义航点，`-RollingStraight` 提供共线预设。

青线是 Python 当前选定的已提交导航参考，在整段参考上均匀取 25 个点；曲线带原证书摘要。参考结束或进入起降阶段时清除青线。绿线来自 Unity 收到的实际物理位置历史。面板显示任务阶段、实际速度和曲线/共线衔接次数。曲线仍按 0.15 m/s 参考上限执行，末端仍停车。

## 实际 Editor 验收

Unity 6000.3.15f1 实际 Game View 按钮验收通过。首架次按计划暂停并由 Reset 中断，第二架次完成起飞、4 次曲线和 7 次共线衔接、降落与停机。服务端在首飞前也拒绝了曲线预设模式的自定义任务请求。

完整任务为 187.171 仿真秒，187,171 条物理样本与冻结的首轮 Python 曲线主任务逐字节一致，峰值物理速度约 0.179 m/s。审计关联 9,373 条 Unity 显示记录与各自架次的物理提交，核对所有曲线证书、计数、选定参考与实际渲染顶点。位置误差小于 2.64e-7 m，参考顶点误差小于 2.36e-7 m。60 项 Python 回归测试通过，C# 合约检查通过并覆盖 501 条历史回放帧。

首次离线审计误用了参考起点的浮点精确比较。Unity 序列化产生的最大差值为 1.42e-14 s，复审沿用 1e-12 s 时间戳容差。原失败报告与源码快照保留，复审使用同一份飞行记录。

## 现场录制与复现

现场 Game View 片段包含首个转弯，覆盖仿真 46.001–56.001 s，保留 25.72 s 原墙钟时长。229 张源画面逐张关联到物理提交。本机这段捕获的仿真秒与墙钟秒之比约 0.39。完整飞行证据、视频路径与哈希见[结果索引](../../results/autonomy/curve_viewer_summary.json)。

独立验收使用[预声明协议](../../configs/autonomy/curve_viewer_v1.json)，需要能访问协议中的历史曲线基线、Unity Editor 和本地 FFmpeg。

```powershell
$env:OPENBLAS_NUM_THREADS='1'
$env:OMP_NUM_THREADS='1'
$env:MKL_NUM_THREADS='1'
.venv\Scripts\python.exe -m tools.accept_curve_viewer --output-root <证据目录> --ffmpeg <FFmpeg可执行文件>
```

下一阶段 M3 将允许活动曲线接入新曲线，以减少分段算法造成的停车。当前证据只覆盖固定路线和现有低速门槛。
