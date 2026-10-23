# 最新中噪声飞行与森林基线的 Unity 回放验证

2026-10-23 完成两次真实 Unity 6000.3.15f1 Editor Play Mode 验证，状态 **PASS_UNITY_REPLAY_VERIFICATION**。本轮直接读取已经通过物理验收的记录，没有重跑数值飞行。

两份数据的范围不同：最新 `guard_observed_medium` 使用通用障碍测试地图，没有森林外观元数据；森林任务使用已有的 L1 理想传感器估计反馈基线。本轮不能证明新的有界拒绝策略已经通过森林噪声联合飞行验收。

|核对项目|最新中噪声主任务|已有 L1 森林基线|
|---|---:|---:|
|实际 Unity 状态匹配|6,075|5,740|
|森林状态匹配|不适用|5,740|
|场景修订匹配|647|285|
|最大位置显示误差|3.652e-6 m 以下|3.652e-6 m 以下|
|最大姿态显示误差|1.635e-8 rad 以下|1.635e-8 rad 以下|
|最大场景几何显示误差|6.943e-8 m 以下|7.096e-7 m 以下|
|真实 Game View 视频帧|707|669|
|完整源记录时长|211.761 s|209.481 s|

两次回放均实际显示 READY、TAKEOFF、HOVER、NAVIGATE、LAND、COMPLETED。真实 Transform、坐标和四元数映射、控制按钮、暂停、重置、数据过期保持、断连保持，以及无 Unity 物理控制器的显示约束均通过原有验收。Editor 报告无运行错误，回放服务和本轮创建的 Editor 进程均已关闭。

森林验证还覆盖自然外观与调试层切换：树木实体、原始障碍边界、规划路径和观测数据对应同一份源场景；切换显示层不推进源状态。人工检查了巡航、完成及调试层截图。总览视角下，机体有时会被树冠遮挡；这是展示可读性的现有限制，跟随视角入口保留。

## 视频与证据

视频来自真实 Unity Game View 的帧末截图，保留每帧源状态索引、仿真时间、位置、姿态及 SHA-256。编码后均完成全片解码检查。所有原始物理记录及源 CSV 保持不变。

- [最新中噪声完整视频](E:/deepseekworks/QuadControl-Lab-v2-autonomy/results/autonomy/unity-acceptance-1f9cd6c3245b480cb6940a6a672d8dd4/video-export-d0b2a13ba8f9436bb7425d2edfac273a/demonstration.mp4)
- [森林基线完整视频](E:/deepseekworks/QuadControl-Lab-v2-autonomy/results/autonomy/unity-acceptance-8843e125272b4a1a906b886311cc1c26/video-export-f44fc2e32bef494ab9818f4565bf26ed/demonstration.mp4)
- [森林巡航截图](E:/deepseekworks/QuadControl-Lab-v2-autonomy/results/autonomy/unity-acceptance-8843e125272b4a1a906b886311cc1c26/forest-flight.png)
- [森林完成截图](E:/deepseekworks/QuadControl-Lab-v2-autonomy/results/autonomy/unity-acceptance-8843e125272b4a1a906b886311cc1c26/forest-completed.png)
- [森林调试层截图](E:/deepseekworks/QuadControl-Lab-v2-autonomy/results/autonomy/unity-acceptance-8843e125272b4a1a906b886311cc1c26/forest-audit.png)
- [本机完整交付报告](E:/deepseekworks/QuadControl-Lab-v2-autonomy/results/autonomy/unity-replay-delivery-2af37566e5b44e33a1a48106e05a8264/report.json)
- [跨机器可读摘要](../../results/autonomy/guarded_unity_summary.json)

本机 E/C 盘路径是原始证据位置，不是 GitHub 下载链接。截图、帧和视频保留本地；仓库包含源码修正、报告和摘要。

## 手动回放入口

在本机仓库根目录运行：

```powershell
$delivery = Get-Content results/autonomy/guarded_unity_replay.json -Raw | ConvertFrom-Json
$case = $delivery.cases | Where-Object id -eq 'guard_observed_medium'
# 森林基线可改选 forest_level1_baseline。
.\tools\run_viewer.ps1 -Source $case.source -Duration $case.duration_s
```

打开 `unity/QuadControlViewer/Assets/Scenes/Viewer.unity`，进入 Play Mode，点击 **Connect Python**，再点 **Play**。默认端口为 5057；场景与航迹随数据自动加载。新克隆若缺少原始记录，需要先按对应协议生成或取得这些数据；摘要不能替代源 CSV 和场景文件。

再次执行实际 Editor 验收：

```powershell
.venv\Scripts\python.exe -m tools.accept_viewer --source $case.source --complete-mission --video
```

视频工具原来强制导入未列入数值环境依赖的 `imageio_ffmpeg`，导致导出无法启动。现在支持显式 `--ffmpeg`，可以使用已有 FFmpeg 二进制而不修改数值环境；未指定时保留可选的 imageio-ffmpeg 路径。本轮两份视频均通过这个新入口完成编码和解码验证。

```powershell
.venv\Scripts\python.exe -m tools.encode_viewer_video --acceptance <本次验收目录> --source $case.source --require-complete --ffmpeg <FFmpeg可执行文件>
```

本机官方安装入口目前仍返回 Unity CLI 0.1.0-beta.3，缺少技能文档所述的新版 status/self-update 命令。本轮使用工程已有的 Editor Play Mode 验收入口，直接检查实际画面和逐帧状态。

下一步应将新抗噪估计器与真实森林任务联合验证，再继续升级定位来源。真实 GPS、相机输入、风扰动及实机表现仍未验证。

后续更新：L1 新抗噪模式的四次完整森林飞行及其主任务 Unity 回放已单独通过，见 [森林联合验证交付](guarded_forest_delivery.md)。本文继续保留此前两份独立回放的原范围。
