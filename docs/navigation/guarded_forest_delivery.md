# L1 森林抗噪联合验证结果

2026-10-23 完成，状态 **GUARDED_FOREST_L1_JOINT_PASS**。新抗噪估计器已在原 L1 森林仿真中完成实际联合验证：三个固定中噪声种子和一次额外重复均通过完整飞行与独立证据审计，112 项相关测试通过。预选主任务的真实 Unity Editor 完整回放及视频也通过验收。

## 组合与范围

本轮使用原来的七棵不规则树木、28 个树干/树冠实体及原起终点。树干和树冠参与真实的仿真深度生成及连续净空检查。导航器仅接收观测地图和估计状态，完整树木列表与真值未进入导航器接口。

在该场景上接入既有的中噪声匹配 Q/R/P0、有界单次位置观测拒绝、24 视向扫描、V2 空间证明、位置有界起飞证明和固定 2 s 平滑起转。动力学、控制器、噪声生成器、原森林配置及所有物理/估计验收门槛保持不变。

这是一张已有稀疏森林上的开发验证，仍假设理想航向与深度、已知零偏，以及原显式旋转扫描头。它不构成新的独立 G7、真实 GPS、真实相机或实机验收。

## 四次完整飞行

|任务|噪声种子|结果|仿真时长|位置观测拒绝次数|
|---|---:|---|---:|---:|
|forest_l1_medium|20261021082|完整通过|211.761 s|4|
|forest_l1_medium_seed2|20261021083|完整通过|211.741 s|3|
|forest_l1_medium_seed3|20261021084|完整通过|211.991 s|4|
|forest_l1_medium_repeat|20261021082|完整通过，重复逐位一致|211.761 s|4|

重复任务的完整物理状态及噪声摘要与主任务逐位一致。被拒绝的位置观测全部保留；没有重抽噪声、更换种子、缩短任务或放宽 NIS 接受阈值。

|全组指标|实际最不利值|原门槛|
|---|---:|---:|
|最小表面净空下界|1.411277 m 以上|至少 0.25 m|
|最大跟踪误差|0.042115 m 以下|至多 0.10 m|
|最大位置估计误差|0.008875 m 以下|至多 0.05 m|
|最大飞行速度|0.171934 m/s 以下|至多 0.25 m/s|
|最大空中加速度|0.068831 m/s² 以下|至多 0.50 m/s²|

独立审计从原随机种子重建所有噪声包并重放估计器，核对 NIS、拒绝决策、时效、状态和最终误差；还重建了全频率状态摘要、连续净空、完整任务、起飞空间证明、起转接触/加速度及最终降落停机。共核对 847,254 个已提交物理区间，包含额外重复任务。

## Unity 完整回放

采用预先指定的 `forest_l1_medium` 新飞行记录，使用 Unity 6000.3.15f1 实际进入 Play Mode，直接核对机体 Transform 和场景：

- 6,206 个实际显示状态及森林状态匹配，717 次场景修订匹配。
- 最大位置显示误差约 3.65e-6 m；这是显示转换误差，与上表的估计器误差分开统计。
- READY、TAKEOFF、HOVER、NAVIGATE、LAND、COMPLETED 均实际显示。
- 自然外观、调试层、树木实体、规划路径及观测数据通过核对；显示层切换不推进源状态。
- 724 张真实 Game View 画面帧形成完整视频，保留源状态/时间/姿态与 SHA-256，并完成全片解码检查。
- 人工检查了巡航、完成及调试层截图。总览视角下树冠仍可能遮挡机体，现有跟随视角入口保留。

本轮回放与含噪森林物理记录来自同一主任务。原理想传感器森林视频及前轮通用障碍地图噪声视频作为独立历史记录保留。

## 入口与证据

```powershell
# 完整四任务回归，不依赖本机旧 campaign 的绝对路径：
.venv\Scripts\python.exe -m tools.accept_guarded_covariance --forest --workers 4 --output-root ./results/autonomy/guarded-forest
# 单个任务：
.venv\Scripts\python.exe -m navigation.guarded_forest_development --case forest_l1_medium --output-root ./results/autonomy/guarded-forest-single
# 在本机播放本次通过的记录：
$run = Get-Content results/autonomy/guarded_forest_development.json -Raw | ConvertFrom-Json
.\tools\run_viewer.ps1 -Source $run.unity.source -Duration 211.761
```

在 Unity 打开 Viewer 场景并进入 Play Mode，点击 **Connect Python** 后点击 **Play**。新克隆可按上面的单任务或完整回归入口重新生成源数据；本机结果索引不能替代原始记录。

- [冻结协议](guarded_forest_protocol.md)
- [跨机器可读摘要](../../results/autonomy/guarded_forest_summary.json)
- [本机完整交付报告](C:/Users/15077/.codex/artifacts/quadcontrol-guarded-forest/campaign-a7e6a94f4f1c4493b297f2b8d13453ba/delivery-report.json)
- [四任务验收清单](C:/Users/15077/.codex/artifacts/quadcontrol-guarded-forest/campaign-a7e6a94f4f1c4493b297f2b8d13453ba/manifest.json)
- [112 项测试结果](C:/Users/15077/.codex/artifacts/quadcontrol-guarded-forest/campaign-a7e6a94f4f1c4493b297f2b8d13453ba/unit-tests.xml)
- [本轮含噪森林完整视频](E:/deepseekworks/QuadControl-Lab-v2-autonomy/results/autonomy/unity-acceptance-e35f73b4a439429bba3b8db44e5c86ae/video-export-3e388fb0d86345ddbad05bade051278f/demonstration.mp4)
- [视频逐帧来源与解码证据](E:/deepseekworks/QuadControl-Lab-v2-autonomy/results/autonomy/unity-acceptance-e35f73b4a439429bba3b8db44e5c86ae/video-export-3e388fb0d86345ddbad05bade051278f/video-provenance.json)
- [森林巡航截图](E:/deepseekworks/QuadControl-Lab-v2-autonomy/results/autonomy/unity-acceptance-e35f73b4a439429bba3b8db44e5c86ae/forest-flight.png)
- [完成状态截图](E:/deepseekworks/QuadControl-Lab-v2-autonomy/results/autonomy/unity-acceptance-e35f73b4a439429bba3b8db44e5c86ae/forest-completed.png)
- [调试层截图](E:/deepseekworks/QuadControl-Lab-v2-autonomy/results/autonomy/unity-acceptance-e35f73b4a439429bba3b8db44e5c86ae/forest-audit.png)

原始物理数据、视频及帧保留本机，失败历史未修改。E/C 盘路径不是 GitHub 下载链接。下一阶段按由易到难推进 L2 更密森林的抗噪联合验证。

后续 L2 更密森林抗噪联合验证已完成，见 [L2 交付报告](guarded_forest_l2_delivery.md)。本页保留 L1 原始结果。
