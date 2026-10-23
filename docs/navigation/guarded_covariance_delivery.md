# 有界位置观测拒绝：修复与回归结果

状态：**GUARDED_REGRESSION_PASS**。十二项固定任务的证据审计全部通过：七次完整飞行、五次起飞前精度拒绝。后者不计为飞行成功。104 项相关测试通过。协议和数值源在运行期间保持冻结；所有历史失败记录保留。

## 修复及实际效果

新增显式启用的 `BOUNDED_SINGLE_POSITION_REJECTION_V1`，将一次有限的位置观测拒绝与整个估计器失效区分。位置观测仍按原 NIS 16.27 拒绝，不用于修正状态或收缩协方差，也不刷新通过融合的时间。最多容忍一次连续位置拒绝；持续异常、NIS 大于 65.08 的严重异常、航向异常、非有限值和原有时效/数据校验失败仍终止。旧模式仍保持首次异常立即失效。

主任务在原来 8.5 s 处得到完全相同的 NIS 17.0443557，测量仍被拒绝，但允许保留惯性预测；8.55 s 的下一次位置 NIS 2.3519449 通过原门槛，恢复正常融合。该任务最终在 211.761 s 完成起飞、巡航、降落与停机，四次拒绝均保留在日志中。

高噪声的历史起飞证明需要约 14.4° 的覆盖余量，超过原 12° 上限；GPS 档的参考位置漂移更大。此次没有放宽空间证明。新增基于声明精度的启动检查：初始三维高斯概率球 `sqrt(16.27) * sigma_position` 必须不超过原 0.05 m 定位预算。高噪声约 0.0807 m、GPS 档约 2.0168 m，因此在第一个控制和物理步之前返回 `LOCALIZATION_PRECISION_INSUFFICIENT`。即使某次初始读数偶然准确，也不会跳过该检查。

这是概率性准入检查，不是无界高斯误差的绝对保证；完整飞行仍按原真实误差上限审计。高噪声及 GPS 档尚未具备当前森林近障飞行所需的定位精度，不能解释为这些档位的飞行问题已全部解决。

## 全部固定任务

|任务|种子|结果|仿真秒|保留的预测延续次数|
|---|---:|---|---:|---:|
|guard_known_medium|20261021081|完整飞行通过，兼容对照|180.400|0|
|guard_observed_zero|20261021082|完整飞行通过，兼容对照|211.641|0|
|guard_observed_low|20261021082|完整飞行通过|211.421|4|
|guard_observed_medium|20261021082|完整飞行通过|211.761|4|
|guard_observed_medium_seed2|20261021083|完整飞行通过|211.741|3|
|guard_observed_medium_seed3|20261021084|完整飞行通过|211.991|4|
|guard_observed_medium_repeat|20261021082|完整飞行通过，逐位一致|211.761|4|
|guard_observed_high|20261021082|精度不足，零控制/零物理推进|0|0|
|guard_observed_high_seed2|20261022011|精度不足，零控制/零物理推进|0|0|
|guard_observed_high_seed3|20261022012|精度不足，零控制/零物理推进|0|0|
|guard_observed_gps_scale|20261021082|精度不足，零控制/零物理推进|0|0|
|guard_observed_gps_scale_seed2|20261022013|精度不足，零控制/零物理推进|0|0|

两个兼容对照的物理状态和噪声摘要与上轮逐位相同。同种子中噪声重复也与本轮主任务逐位一致。没有换种子、缩短飞行、重抽噪声、真值回退或删除拒绝测量。

中噪声主任务最大位置估计误差 **0.008875 m 以下**，最大跟踪误差 **0.042115 m 以下**，最大空中加速度 **0.067591 m/s² 以下**，均通过原门槛。三个中噪声种子的完整任务全部通过。原净空、速度、起降、控制时序、估计误差和空间证明约束不变。

## 验证与范围

104 项测试包括与缺失位置修正的状态/协方差逐位对照、连续异常和严重跳变、航向错误、拒绝不能刷新时效、重复时间戳、精度准入、旧模式及相关空间/任务/起转回归。每次飞行都独立重建随机噪声并重放估计器，核对创新及拒绝决策；成功飞行还通过全频率物理状态、连续净空、起飞证明、起转接触/加速度及最终停机审计。

本轮是已有静态地图上的 Python 估计器策略开发，仍假设理想航向/深度及已知零偏，不构成新的独立 G7、真实 GPS 或实机验收。本轮没有运行 Unity Editor 或生成新的 Unity 成功视频。

后续于 2026-10-23 单独完成最新中噪声任务及已有森林基线的真实 Unity 回放验证，见 [可视化交付](guarded_unity_delivery.md)。该后续验证没有重跑本轮物理任务，也不构成森林抗噪联合飞行验收。

- [冻结协议](guarded_covariance_protocol.md)
- [跨机器可读结果摘要](../../results/autonomy/guarded_covariance_summary.json)
- [本机完整验收清单](C:/Users/15077/.codex/artifacts/quadcontrol-guarded-covariance/campaign-e9a86f64f2cc4e3a8d0c68050e5c7140/manifest.json)
- [本机机器可读交付报告](C:/Users/15077/.codex/artifacts/quadcontrol-guarded-covariance/campaign-e9a86f64f2cc4e3a8d0c68050e5c7140/delivery-report.json)
- [修改前失败诊断](C:/Users/15077/.codex/artifacts/quadcontrol-guarded-covariance/campaign-e9a86f64f2cc4e3a8d0c68050e5c7140/prechange-diagnosis.json)
- [测试结果](C:/Users/15077/.codex/artifacts/quadcontrol-guarded-covariance/campaign-e9a86f64f2cc4e3a8d0c68050e5c7140/unit-tests.xml)

原始数据保留本机；上述 C 盘路径不是 GitHub 下载链接。仓库保存协议、源码、测试、报告和小型摘要。
