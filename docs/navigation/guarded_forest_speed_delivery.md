# L2 森林分档提速交付

_2026-10-25，既有 L2 抗噪森林地图上的速度开发实验。_

---

## 📋 结果

状态 **GUARDED_FOREST_SPEED_JOINT_PASS**。0.18 m/s 档全部通过后才启动 0.20 m/s 档；两档各三个固定中噪声种子与一次重复，共八次完整飞行和独立证据审计通过，124 项相关测试通过。两档重复各自与该档主任务逐位一致。预选 0.20 m/s 主任务的真实 Unity 完整回放和视频也通过。

|参考速度 m/s|完整飞行|三主任务时长中位数|配对耗时降幅中位数|最小净空|最大跟踪误差|最大物理速度|
|---:|---:|---:|---:|---:|---:|---:|
|0.18|4/4|218.491 s|13.45%|1.302736 m|0.058348 m|0.214548 m/s|
|0.20|4/4|200.601 s|20.32%|1.303846 m|0.072506 m|0.239048 m/s|

耗时降幅逐个种子与已冻结的历史 0.15 m/s L2 记录比较；它是历史配对基线，不是本轮重跑对照。统计中位数仅使用每档三个主任务，额外重复不当作独立样本。参考速度提高不等于整体任务等比例加快：原主任务有 42 s 悬停、31.8 s 起飞和 32.69 s 降落。[^baseline]

## 🧪 八次任务与原门槛

|任务|噪声种子|本轮时长 s|历史时长 s|耗时减少|位置拒绝|规划 / 地图修订|
|---|---:|---:|---:|---:|---:|---:|
|forest_l2_speed_018_medium|20261021082|221.051|255.851|13.60%|4|13 / 1130|
|forest_l2_speed_018_medium_repeat|20261021082|221.051|255.851|13.60%|4|13 / 1130|
|forest_l2_speed_018_medium_seed2|20261021083|218.491|250.691|12.84%|3|13 / 1125|
|forest_l2_speed_018_medium_seed3|20261021084|217.241|250.991|13.45%|4|13 / 1130|
|forest_l2_speed_020_medium|20261021082|201.551|255.851|21.22%|4|13 / 1090|
|forest_l2_speed_020_medium_repeat|20261021082|201.551|255.851|21.22%|4|13 / 1090|
|forest_l2_speed_020_medium_seed2|20261021083|200.601|250.691|19.98%|3|13 / 1080|
|forest_l2_speed_020_medium_seed3|20261021084|199.991|250.991|20.32%|3|13 / 1099|

原 L2 的 17 棵树/68 个实体、起终点和全部安全门槛保持不变；每次均达到至少 12 次局部规划及 2 次地图修订。全组最小连续表面净空 1.302735535 m（门槛至少 0.25 m），最大跟踪误差 0.072505514 m（至多 0.10 m），最大位置估计误差 0.008874215 m（至多 0.05 m），最大空中加速度 0.128253248 m/s²（至多 0.50 m/s²）。各档最大物理速度均低于原 0.25 m/s 上限。

只改变参考速度上限；原 0.15 m/s² 参考加速度、0.3 m/s³ jerk、控制器、动力学、匹配 Q/R/P0、有界位置拒绝、噪声、固定 2 s 起转和 24 视向扫描保持不变。速度上限同时供导航及任务起降参考使用。未换种子、删失败记录或放宽 NIS/物理门槛。

独立审计重建 1,681,528 个已提交物理区间及全部噪声/估计器决策，核对连续净空、任务到达、起飞证明、接触、降落与最终停机。独立审计进程只改变运行调度，未改变审计算法。源文件及测试 SHA-256 在整组执行期间保持冻结。

## 🎬 实际 Unity 回放

Unity 6000.3.15f1 实际进入 Play Mode，使用预先指定的 `forest_l2_speed_020_medium` 新轨迹，完整显示 READY、TAKEOFF、HOVER、NAVIGATE、LAND、COMPLETED。实际核对 5,969 个显示状态、5,969 个森林状态及 1,085 次场景修订；最大位置显示误差 3.65114793e-06 m。自然外观和调试层均通过。

687 张实际 Game View 画面帧生成完整视频；逐帧源状态、源 CSV/视频 SHA-256 与全片解码检查通过。已人工检查巡航、完成和调试层截图，场景与任务标识正确；总览视角下机体较小，树冠仍可能遮挡部分位置，现有跟随视角入口保留。Unity 仍仅显示 Python 已提交的状态。初次隐藏窗口时，Editor 延迟回调没有推进；通过激活该窗口恢复，随后实际状态和时间递增，完整验收在原时间预算内通过，未改源码或飞行数据。恢复记录见整轮目录的 `unity-window-recovery.json`。

## ▶️ 重现与证据

```powershell
.venv\Scripts\python.exe -m tools.accept_guarded_covariance --forest --forest-level 2 --forest-speed --workers 4 --output-root ./results/autonomy/guarded-forest-speed
$run = Get-Content results/autonomy/guarded_forest_speed_development.json -Raw | ConvertFrom-Json
.\tools\run_viewer.ps1 -Source $run.unity.source -Duration 201.551
```

打开 Unity Viewer 场景并进入 Play Mode，点击 **Connect Python** 后点击 **Play**。新克隆需先重新生成物理记录，本机索引不能替代原始数据。

- [冻结实验协议](guarded_forest_speed_protocol.md)与[机读配置](../../configs/autonomy/guarded_forest_speed_v1.json)
- [跨机器可读摘要](../../results/autonomy/guarded_forest_speed_summary.json)
- [整轮报告](C:/Users/15077/.codex/artifacts/quadcontrol-guarded-forest-speed/campaign-2b7ce56402b14790befad2abc24e3093/delivery-report.json)与[任务清单](C:/Users/15077/.codex/artifacts/quadcontrol-guarded-forest-speed/campaign-2b7ce56402b14790befad2abc24e3093/manifest.json)
- [124 项测试证据](C:/Users/15077/.codex/artifacts/quadcontrol-guarded-forest-speed/campaign-2b7ce56402b14790befad2abc24e3093/unit-tests.xml)
- [完整视频](E:/deepseekworks/QuadControl-Lab-v2-autonomy/results/autonomy/unity-acceptance-da62013aebff48dc98bb4dd48e0066ec/video-export-ad789e784a04462b94f3f7d305e40dab/demonstration.mp4)与[视频来源/解码证据](E:/deepseekworks/QuadControl-Lab-v2-autonomy/results/autonomy/unity-acceptance-da62013aebff48dc98bb4dd48e0066ec/video-export-ad789e784a04462b94f3f7d305e40dab/video-provenance.json)
- [巡航](E:/deepseekworks/QuadControl-Lab-v2-autonomy/results/autonomy/unity-acceptance-da62013aebff48dc98bb4dd48e0066ec/forest-flight.png)、[完成](E:/deepseekworks/QuadControl-Lab-v2-autonomy/results/autonomy/unity-acceptance-da62013aebff48dc98bb4dd48e0066ec/forest-completed.png)、[调试层](E:/deepseekworks/QuadControl-Lab-v2-autonomy/results/autonomy/unity-acceptance-da62013aebff48dc98bb4dd48e0066ec/forest-audit.png)截图

原始物理记录、源快照、截图和视频保留本机，E/C 盘路径不是 GitHub 下载链接。历史结果不改写。新协议冻结的历史 L2 摘要通过 `.gitattributes` 保留实际原始字节，避免 Git 换行转换破坏依赖 SHA-256；摘要 JSON 数值未改。

## 📏 适用范围

这是既有静态地图、三个固定中噪声种子的开发结果，仍假设理想航向/深度、已知零偏、本地 ENU 白噪声位置辅助和 24 视向扫描头。没有验证真实 GPS、风扰动、丢包、真实相机或实机，也不构成新独立 G7。本轮最高只验证到 0.20 m/s，不自动修改旧默认速度或继续增加速度。最高档物理速度距原上限仅余 0.010952 m/s（约 4.38%），后续优先验证传感器延迟与短时丢包，不据此继续提高速度。

[^baseline]: [0.15 m/s L2 交付](guarded_forest_l2_delivery.md)及其[冻结摘要](../../results/autonomy/guarded_forest_l2_summary.json)；主任务阶段时长来自该报告链接的原始物理 manifest 中 `observed_navigation.mission.transitions`。

后续定位传输故障验证已完成，见[延迟与丢包交付](position_transport_delivery.md)。本页保留原提速结果。
