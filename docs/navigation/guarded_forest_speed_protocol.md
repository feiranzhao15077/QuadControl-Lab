# L2 森林分档提速实验协议

_2026-10-25，在首个提速物理任务前冻结；现有地图开发验证。_

---

## 📋 目的与固定条件

以已通过的 0.15 m/s L2 抗噪联合飞行为历史基线，依次评估 **0.18、0.20 m/s** 参考速度。每档固定三个既有中噪声种子及一次额外重复，不换种子、不改几何。历史基线是配对比较依据，不冒充本轮重跑对照。

只改 `reference_limit_overrides.speed_mps`；此参数也供任务起降参考使用，不能解释为只改变水平巡航。原 0.15 m/s² 参考加速度、0.3 m/s³ jerk、动力学、控制器、估计器 Q/R/P0、有界位置拒绝、2 s 平滑起转、24 视向扫描和 L2 的 17 棵树/68 个实体保持不变。

PX4 将目标速度与加速度、jerk 约束分别配置，给本轮分离参数提供参考；本项目继续使用已有五次多项式参考生成器，没有移植 PX4 控制器。[^1]

## 🧪 固定任务与晋级规则

每档使用种子 20261021082、20261021083、20261021084，重复种子为 20261021082。任务前缀分别为 `forest_l2_speed_018_medium` 和 `forest_l2_speed_020_medium`，附加 `_seed2`、`_seed3`、`_repeat`。

```mermaid
flowchart LR
    accTitle: L2 speed ladder admission
    accDescr: All four flights and evidence audits at 0.18 metres per second must pass before 0.20 starts. A failure stops escalation and preserves all results.
    A["历史 0.15 m/s 基线"] --> B["0.18 m/s：三种子与重复"]
    B --> C{"全飞行、审计和重复通过？"}
    C -->|是| D["0.20 m/s：三种子与重复"]
    C -->|否| E["停止晋级，保留失败及未运行任务"]
    D --> F["报告结果；整组通过才制作预选成功视频"]
```

不把失败档换为新种子或改小噪声。0.20 m/s 主任务是预选 Unity 成功回放源；若任一档失败，只报告实际失败与停止情况，不用别的成功任务替代整组成功。不得自动增加到更高速度。

## 📏 验收与证据

|项目|保持的门槛|
|---|---:|
|最小表面净空|至少 0.25 m|
|最大物理速度|至多 0.25 m/s|
|最大跟踪误差|至多 0.10 m|
|最大位置估计误差|至多 0.05 m|
|最大空中加速度|至多 0.50 m/s²|
|局部规划/地图修订|至少 12 / 2|
|仿真任务预算/物理步长|450 s / 0.001 s|

其他 NIS、时效、姿态、接触、降落与停机门槛沿用原配置。每档实际参考速度峰值不得超出该档，完整任务须达到该档减 0.005 m/s，避免只飞保持段便声称提速验证。全频率独立审计重建噪声、估计器、连续净空、任务、起转和接触。审计在独立进程中并行运行，算法与数值门槛不变。

源文件和测试摘要在整轮运行中冻结。原始结果、失败、协议依赖和历史基线摘要均保存 SHA-256。比较各档总任务时间、真实速度峰值、跟踪误差和净空；不能由参考速度比例直接推算整体任务提速。

## ▶️ 运行与边界

```powershell
.venv\Scripts\python.exe -m tools.accept_guarded_covariance --forest --forest-level 2 --forest-speed --workers 4 --output-root ./results/autonomy/guarded-forest-speed
# 单任务入口不代替整组晋级验收：
.venv\Scripts\python.exe -m navigation.guarded_forest_development --case forest_l2_speed_018_medium --output-root ./results/autonomy/guarded-forest-speed-single
```

冻结机读协议：[guarded_forest_speed_v1.json](../../configs/autonomy/guarded_forest_speed_v1.json)。历史基线：[L2 报告](guarded_forest_l2_delivery.md)与[可移植摘要](../../results/autonomy/guarded_forest_l2_summary.json)。

依旧假设理想航向/深度、已知零偏和本地 ENU 白噪声位置辅助，无风、丢包、真实相机、真实 GPS 或实机验收。Python 独占物理状态和仿真时钟，Unity 仅显示已提交状态。

[^1]: [PX4: Jerk-limited type trajectory for multicopters](https://docs.px4.io/main/en/config_mc/mc_jerk_limited_type_trajectory)，2026-10-25 查阅。
