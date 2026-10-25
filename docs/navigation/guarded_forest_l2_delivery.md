# L2 更密森林抗噪联合验证结果

2026-10-23 完成，状态 **GUARDED_FOREST_L2_JOINT_PASS**。原 L2 森林上的三个固定中噪声种子和一次重复均通过完整飞行、独立证据审计及原导航门槛，119 项相关测试通过。预选主任务的真实 Unity Editor 完整回放和视频通过验收。

## 场景与实现

沿用原 L2 不规则森林的 17 棵树、68 个树干/树冠实体、起终点和世界边界。树木实体参与仿真深度生成与连续净空计算，完整树木地图和真值未进入导航器接口。每次飞行均需至少 12 次局部规划和 2 次地图修订。

本轮将已有匹配 Q/R/P0 的有界位置观测拒绝模式接入 L2，并将配置选择、源摘要和审计范围扩展到相应等级。原 L1 配置和运行入口保留。动力学、控制器、噪声生成器、原 L2 几何及所有物理/估计门槛未改。

参考速度仍为 0.15 m/s，物理步长 0.001 s，任务仿真预算仍为 450 s。单进程墙钟资源上限设为 7200 s，不能替代或放宽仿真任务预算。提速未纳入本轮。

## 四次完整飞行

|任务|噪声种子|结果|仿真时长|位置观测拒绝次数|局部规划|地图修订|
|---|---:|---|---:|---:|---:|---:|
|forest_l2_medium|20261021082|完整通过|255.851 s|7|13|1189|
|forest_l2_medium_repeat|20261021082|完整通过|255.851 s|7|13|1189|
|forest_l2_medium_seed2|20261021083|完整通过|250.691 s|5|13|1194|
|forest_l2_medium_seed3|20261021084|完整通过|250.991 s|5|13|1218|

额外重复与主任务的完整物理状态及噪声摘要逐位一致。所有拒绝事件均保留，没有重抽噪声、更换种子、缩短任务或放宽 NIS 接受阈值。

|全组指标|实际最不利值|原门槛|
|---|---:|---:|
|最小表面净空下界|1.299758676 m|至少 0.25 m|
|最大跟踪误差|0.049366327 m|至多 0.10 m|
|最大位置估计误差|0.008874215 m|至多 0.05 m|
|最大飞行速度|0.173543615 m/s|至多 0.25 m/s|
|最大空中加速度|0.069191878 m/s²|至多 0.50 m/s²|

独立审计从固定种子重建全部噪声包并重放估计器，核对创新 NIS、拒绝决策、辅助定位时效、状态和最终误差；共重建 1,013,384 个已提交物理区间（含重复），检查连续净空、任务到达、起飞空间证明、固定 2 s 起转、地面接触、降落和最终停机。四次均验证原 L2 额外导航门槛。

## 实际 Unity 回放与视频

预先指定的 `forest_l2_medium` 新轨迹在 Unity 6000.3.15f1 中实际进入 Play Mode：

- 7,489 个实际显示状态及 7,489 个森林状态匹配，1,186 次场景修订匹配。
- 最大位置显示误差 3.65114793e-06 m，与物理跟踪误差、估计器误差分开统计。
- READY、TAKEOFF、HOVER、NAVIGATE、LAND、COMPLETED 均实际显示；自然外观和调试层均核对通过。
- 870 张实际 Game View 画面帧生成完整视频，源 CSV 摘要、逐帧状态与姿态、视频摘要及全片解码检查均通过。

已人工检查巡航、完成和调试层截图，L2 场景与任务状态正确显示。总览视角下机体较小，部分位置仍可能被树冠遮挡，现有跟随视角入口保留。Unity 仅显示 Python 已提交的状态，未接管动力学。

## 重现入口与证据

```powershell
.venv\Scripts\python.exe -m tools.accept_guarded_covariance --forest --forest-level 2 --workers 4 --output-root ./results/autonomy/guarded-forest-l2
.venv\Scripts\python.exe -m navigation.guarded_forest_development --case forest_l2_medium --output-root ./results/autonomy/guarded-forest-l2-single
$run = Get-Content results/autonomy/guarded_forest_l2_development.json -Raw | ConvertFrom-Json
.\tools\run_viewer.ps1 -Source $run.unity.source -Duration 255.851
```

在 Unity 打开 Viewer 场景并进入 Play Mode，点击 **Connect Python** 后点击 **Play**。新克隆需重新生成物理源数据，本机索引不能替代原始记录。

- [冻结协议](guarded_forest_l2_protocol.md)
- [跨机器可读摘要](../../results/autonomy/guarded_forest_l2_summary.json)
- [完整交付报告](C:/Users/15077/.codex/artifacts/quadcontrol-guarded-forest-l2/campaign-20ed76c6d06446638fa73cf5888197fa/delivery-report.json)
- [四任务清单](C:/Users/15077/.codex/artifacts/quadcontrol-guarded-forest-l2/campaign-20ed76c6d06446638fa73cf5888197fa/manifest.json)
- [119 项测试结果](C:/Users/15077/.codex/artifacts/quadcontrol-guarded-forest-l2/campaign-20ed76c6d06446638fa73cf5888197fa/unit-tests.xml)
- [含噪 L2 森林完整视频](E:/deepseekworks/QuadControl-Lab-v2-autonomy/results/autonomy/unity-acceptance-3920c8ef112a456387cb1f7fa6e440a3/video-export-7f0ee221776848b4be028451ee18745f/demonstration.mp4)
- [视频来源与解码证据](E:/deepseekworks/QuadControl-Lab-v2-autonomy/results/autonomy/unity-acceptance-3920c8ef112a456387cb1f7fa6e440a3/video-export-7f0ee221776848b4be028451ee18745f/video-provenance.json)
- [巡航截图](E:/deepseekworks/QuadControl-Lab-v2-autonomy/results/autonomy/unity-acceptance-3920c8ef112a456387cb1f7fa6e440a3/forest-flight.png)
- [完成截图](E:/deepseekworks/QuadControl-Lab-v2-autonomy/results/autonomy/unity-acceptance-3920c8ef112a456387cb1f7fa6e440a3/forest-completed.png)
- [调试层截图](E:/deepseekworks/QuadControl-Lab-v2-autonomy/results/autonomy/unity-acceptance-3920c8ef112a456387cb1f7fa6e440a3/forest-audit.png)

原始物理记录、源快照和视频保留本机；E/C 盘路径不是 GitHub 下载链接。历史失败和 L1 结果未改写。

本轮是一张既有 L2 地图、三个固定种子加重复的开发验证，仍假设理想航向/深度、已知零偏和显式 24 视向扫描头。它不构成独立 G7、真实 GPS、风扰动、丢包、真实相机或实机验收。后续可单独冻结速度阶梯实验，逐档检验规划、跟踪与净空余量。

后续 0.18 / 0.20 m/s 两档提速已完成，见[分档提速交付](guarded_forest_speed_delivery.md)。本页保留原 0.15 m/s 基线。
