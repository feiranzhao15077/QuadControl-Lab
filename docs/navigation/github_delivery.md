# GitHub 交付说明

本分支汇总 Python 自主导航、传感器估计、静态/森林场景、任务状态机、Unity Viewer、噪声开发和协方差匹配工作。Python 是唯一的物理状态和仿真时钟来源，Unity 仅显示已经提交的状态。

## 当前结果

|阶段|结果与边界|报告|
|---|---|---|
|独立场景 G7 v2|80/80 新任务、4 次额外确定性重复通过；限定理想辅助定位/深度、静态地图等原协议假设|[G7 v2](phase7_v2_delivery.md)|
|平滑起转 v2|6 个主任务完整飞行通过，2 个原高噪声拒绝保持一致，1 次重复逐位一致；91 项测试和实际 Unity 完整回放通过|[起转报告](takeoff_startup_delivery.md)|
|协方差匹配 v1|100 项测试通过，8,192 条统计试验经独立审计；12 次任务中 2 个兼容对照完整通过，10 个匹配模式任务仍失败（5 个 NIS、5 个启动认证）|[匹配报告](covariance_matching_delivery.md)|
|有界位置观测拒绝|104 项测试和全部 12 项证据审计通过；7 次完整飞行、5 次起飞前精度拒绝，三个中噪声种子均完成；重复和兼容对照逐位一致|[修复报告](guarded_covariance_delivery.md)|
|后续 Unity 回放|最新中噪声障碍地图任务匹配 6,075 个显示状态；已有理想传感器 L1 森林基线匹配 5,740 个状态。两份真实画面视频通过解码，尚非抗噪森林联合飞行验收|[可视化报告](guarded_unity_delivery.md)|
|L1 抗噪森林联合验证|三个固定中噪声种子与一次重复均完整通过，112 项测试及全部证据审计通过；同一含噪森林主任务的真实 Unity 回放匹配 6,206 个状态、视频 724 帧|[森林联合报告](guarded_forest_delivery.md)|
|L2 更密森林抗噪联合验证|三个固定种子与一次逐位一致重复均完整通过，119 项测试及全部独立审计通过；17 棵树/68 个实体、每次 13 次局部规划，最小净空 1.299759 m；真实 Unity 完整回放与视频通过|[L2 联合报告](guarded_forest_l2_delivery.md)|
|L2 分档提速|0.18、0.20 m/s 各四次完整飞行及独立审计通过，两次重复逐位一致；124 项测试通过；最小净空 1.302736 m；预选高档真实 Unity 完整回放和视频通过，原门槛与默认参数保留|[提速报告](guarded_forest_speed_delivery.md)|
|定位传输故障验证|50ms 丢包三种子与重复完整通过；20ms 延迟、200ms 丢包按原规则拒绝，保留 FAILED 状态，未实现安全降落；134 项测试、全部独立证据及短丢包 Unity 完整回放/视频通过|[传输报告](position_transport_delivery.md)|
|有界延迟定位融合|20ms 延迟三种子及重复完整起降；零延迟完整状态摘要不变；窗口越界和长丢包仍拒绝；149 项测试及独立审计、实际 Unity 回放视频通过|[延迟融合报告](delayed_position_delivery.md)|

协方差匹配及有界拒绝均为可选实验模式。后者修复了低、中噪声长任务被单次位置创新拒绝终止的问题；高噪声/GPS 档仍因精度不足拒绝启动，不能算飞行通过。原阈值与失败记录保留，尚未实现真实 GPS、风扰动或实机鲁棒性验收。

## 上传范围

仓库包含源代码、冻结配置、Unity `Assets/Packages/ProjectSettings`、测试、协议、报告和小型结果索引。原始全频率 CSV/JSONL、运行源快照、逐帧截图、视频、虚拟环境和 Unity 缓存保留在原机器，不加入 Git 历史。

历史报告及结果索引中的 `C:/...`、`E:/...` 是本机证据位置，不是 GitHub 下载链接。便于跨机器阅读的汇总见 [结果摘要](../../results/autonomy/publication_summary.json)。原始文件未删除，历史失败也未改写。

## 运行入口

在 Python 3.11 环境安装 `requirements-autonomy.txt`。查看 [自主导航总览](README.md) 和各阶段协议后，选择明确的单任务入口，例如：

```powershell
python -m navigation.takeoff_development --case start_observed_medium --output-root ./results/autonomy/local-startup
python -m navigation.covariance_development --case cov_observed_medium --output-root ./results/autonomy/local-covariance
python -m navigation.guarded_covariance_development --case guard_observed_medium --output-root ./results/autonomy/local-guarded
```

单任务失败时返回非零退出码并保留记录；匹配案例触发原拒绝规则属于当前已记录的实验结果。依赖历史基线的完整 campaign 审计入口需要相应原始基线文件，只有本仓库中的摘要不能替代这些原始证据。

Unity 工程位于 `unity/QuadControlViewer`，实际验证使用 Unity 6000.3.15f1。先参考已有 [阶段 1 交付](phase1_delivery.md) 和工程工具入口；工程缓存会由 Editor 重新生成。
