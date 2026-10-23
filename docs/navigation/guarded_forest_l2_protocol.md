# L2 更密森林抗噪联合验证协议

2026-10-23 首次运行前声明，冻结配置 `configs/autonomy/guarded_forest_l2_v1.json`。在原 L2 混合密度森林上组合已通过 L1 的抗噪模式；本轮参考速度仍为 0.15 m/s。

场景固定为原 17 棵树、68 个树干/树冠实体，起点 `[-5,0,2.5]`、目标 `[5,0,2.5]`。原遮挡测量测试和静态可达性见证保留；见证路径及完整树木地图均不传给导航器。保留原 L2 至少 12 次局部规划、至少两次地图修订及所有物理门槛。

估计器、噪声生成、200 Hz IMU、20 Hz 局部位置、原匹配 Q/R/P0、有界单次位置拒绝、24 视向扫描、起飞证明和 2 s 平滑起转沿用 L1。动力学和控制器不变。保持 1 ms 物理步、0.25 m/s 速度上限、0.25 m 最小表面净空、0.1 m 跟踪预算、0.05 m 定位误差预算和 0.5 m/s² 空中加速度上限；NIS、时效、接触和停机门槛不变。

|固定任务|噪声种子|用途|
|---|---:|---|
|forest_l2_medium|20261021082|主任务与唯一预选 Unity 成功回放源|
|forest_l2_medium_seed2|20261021083|第二种子|
|forest_l2_medium_seed3|20261021084|第三种子|
|forest_l2_medium_repeat|20261021082|主任务的额外确定性重复|

四个任务都运行到原终止条件，所有失败和被拒绝观测保留。重复核对物理状态与噪声摘要。独立进程可并行；单进程墙钟上限 7,200 s 仅用于执行资源管理，不改变原 450 s 仿真任务预算。

先完成组合、树冠实体、实际遮挡、地图访问隔离及相关回归测试。每次任务独立重建随机噪声并重放估计器，核对 NIS/时效/状态、完整物理区间和连续净空、起飞证明、起转接触/加速度及降落停机。预选主任务通过后，才用同一份新数据进行真实 Unity Editor 完整回放及视频验证；不会更换成功种子。

```powershell
.venv\Scripts\python.exe -m tools.accept_guarded_covariance --forest --forest-level 2 --workers 4 --output-root ./results/autonomy/guarded-forest-l2
# 单任务：
.venv\Scripts\python.exe -m navigation.guarded_forest_development --case forest_l2_medium --output-root ./results/autonomy/guarded-forest-l2-single
```

范围限于一张既有 L2 静态仿真地图、三个固定中噪声种子及一次重复。仍假设理想深度与航向、已知零偏和原扫描头模型；不是独立 G7、真实 GPS、真实相机或实机验收。L1 历史配置和记录保持不变。
