# 传感器—估计器协方差匹配结果

状态：**COVARIANCE_MATCHING_IMPLEMENTED_AND_CHARACTERIZED**。匹配实现、100 项相关测试、8,192 条成对统计试验及全部 12 次固定任务的证据审计完成。完整物理飞行通过 2 次，失败 10 次；失败保留并按原门槛报告，不能将本轮“分析完成”解释为全部飞行通过。

原始任务总清单由于审计脚本的配置变量被噪声重建数组覆盖，出现 IndexError 并保留 FAILED_COVARIANCE_EVIDENCE。物理状态和测量日志未受影响。全部原任务结束后，仅修正 `tools/audit_noise.py` 的配置变量名，在同一批已保存物理记录上重放审计；没有重跑物理任务、重抽噪声或修改原清单。修正后的审计源、原始错误和独立审计清单分别保存。

## 已完成的修正

位置测量和首次位置先验的协方差按声明标准差平方设置。初速度来自原显式静止先验；初始姿态方差根据重力对准的噪声尺度及原航向正则项设置保守界。IMU 过程协方差按现有区间平均噪声模型的实际传播 Jacobian 设置，包含中点旋转及交叉项。独立数值差分和 5,000 次蒙特卡洛测试通过。配置不根据飞行结果或真实状态调参。

默认旧配置、全零噪声路径均保留；已知地图和全零噪声两个完整对照与起转 v2 状态/噪声摘要逐位相同，额外重复任务也逐位一致。58 个 core/controllers/simulation 与噪声生成核心文件、全部原配置摘要保持一致。所有原 NIS、时效、定位精度、净空、速度、加速度、规划和起落停机门槛未变。

## 成对静止统计试验

每档 1,024 个预声明连续种子，旧/新配置使用完全相同测量，共 8,192 条记录。每条试验 50 ms，不是飞行。所有初始化及创新拒绝均保留，NIS 均值包括被拒绝创新，未删除高值或重抽样。

独立审计从种子重建全部 4,096 组噪声序列、核对 8,192 条成对记录及其创新协方差、NIS、门槛、拒绝计数和均值，结果通过。

|定位噪声|旧配置创新拒绝|匹配配置创新拒绝|匹配后初始化拒绝|匹配 NIS 均值|初始误差 >5cm|
|---|---:|---:|---:|---:|---:|
|low|0|0|0|2.866917|0/1024|
|medium|0|0|0|2.867076|0/1024|
|high|231|0|2|2.869629|96/1024|
|gps_scale|1022|0|2|2.869710|1024/1024|

正确匹配后，各档三维位置创新的平均 NIS 约 2.87，与理论尺度 3 接近；旧配置在高噪声/GPS 量级下明显低估测量不确定性。两组的初始化拒绝仍按原重力/静止校验发生，未跳过。

## 十二次完整任务尝试

|任务|种子|完整飞行结果|终止仿真秒|分类|
|---|---:|---|---:|---|
|cov_known_medium|20261021081|COMPLETED|180.400|FULL_FLIGHT_PASS|
|cov_observed_zero|20261021082|COMPLETED|211.641|FULL_FLIGHT_PASS|
|cov_observed_low|20261021082|FAILED|8.500|ORIGINAL_NIS_GATE_REJECTED|
|cov_observed_medium|20261021082|FAILED|8.500|ORIGINAL_NIS_GATE_REJECTED|
|cov_observed_high|20261021082|FAILED|3.010|BOOTSTRAP_CERTIFICATION_REJECTED|
|cov_observed_gps_scale|20261021082|FAILED|3.010|BOOTSTRAP_CERTIFICATION_REJECTED|
|cov_observed_medium_seed2|20261021083|FAILED|153.150|ORIGINAL_NIS_GATE_REJECTED|
|cov_observed_medium_seed3|20261021084|FAILED|47.650|ORIGINAL_NIS_GATE_REJECTED|
|cov_observed_medium_repeat|20261021082|FAILED|8.500|ORIGINAL_NIS_GATE_REJECTED|
|cov_observed_high_seed2|20261022011|FAILED|3.010|BOOTSTRAP_CERTIFICATION_REJECTED|
|cov_observed_high_seed3|20261022012|FAILED|3.010|BOOTSTRAP_CERTIFICATION_REJECTED|
|cov_observed_gps_scale_seed2|20261022013|FAILED|3.010|BOOTSTRAP_CERTIFICATION_REJECTED|

分类计数：`{"BOOTSTRAP_CERTIFICATION_REJECTED": 5, "FULL_FLIGHT_PASS": 2, "ORIGINAL_NIS_GATE_REJECTED": 5}`。每次任务运行到原终止条件；原失败、完整状态、真实噪声包、估计器重放、接触/加速度、启动空间证明与完整飞行审计均保留。新增固定种子用于已有地图上的噪声回归，不构成新地图或独立 G7 验收。

## 仍然存在的边界

协方差匹配使测量权重和创新检验尺度合理，不会凭空提高传感器精度。GPS 量级 1,024 个初始位置误差全部超过现有 5 cm 定位预算；高噪声组也有 96/1,024 次超过，不能因为创新被接受就允许其通过完整飞行门槛。

此外，原流程在单次创新超限后令估计器 INVALID 并终止任务。即使模型正确，无界高斯尾部仍可能越过固定逐次门槛。若假设创新独立且严格服从三维高斯，则阈值 16.27 的单次越界概率约 0.000998；4,200 次独立更新至少一次越界的示例概率约 98.49%。这是说明终止策略影响的理想化计算，不是实测飞行概率。本轮没有扩大阈值、跳过坏包、自动恢复或放宽任何门槛。

下一步需要单独设计、审查并验证“拒绝单次异常测量”与“终止整个任务”之间的策略，以及 GPS 精度与森林近障飞行定位预算的匹配。本轮没有将这些新策略静默接入。

## Unity 与原始材料

事先指定的中档案例本轮未通过完整物理验收，因此没有生成本轮“成功飞行”Unity 演示，也没有另选成功种子替代。上轮起转 v2 的成功回放仍按旧估计器范围保留。

- [机器可读报告](C:/Users/15077/.codex/artifacts/quadcontrol-covariance/delivery-d67955ce763d4405a928ac2be8d28764/report.json)
- [十二任务原始验收清单](C:/Users/15077/.codex/artifacts/quadcontrol-covariance/audit-reconciliation-95c93afd6bdc4299a1db698143c195ff/manifest.json)
- [保留的原始审计错误清单](C:/Users/15077/.codex/artifacts/quadcontrol-covariance/campaign-ac4dc1a4701d47cc85344ff631651d36/manifest.json)
- [统计集合清单](C:/Users/15077/.codex/artifacts/quadcontrol-covariance/ensemble-ac74998202cb4daf92f2ca474c4976d5/manifest.json)
- [所有统计试验记录](C:/Users/15077/.codex/artifacts/quadcontrol-covariance/delivery-d67955ce763d4405a928ac2be8d28764/ensemble-trials.jsonl)
- [独立统计审计](C:/Users/15077/.codex/artifacts/quadcontrol-covariance/delivery-d67955ce763d4405a928ac2be8d28764/independent-ensemble-audit.json)
- [测试记录](C:/Users/15077/.codex/artifacts/quadcontrol-covariance/delivery-d67955ce763d4405a928ac2be8d28764/unit-tests.xml)
- [本轮协议](C:/Users/15077/.codex/artifacts/quadcontrol-covariance/delivery-d67955ce763d4405a928ac2be8d28764/protocol.md)
- [修改前拒绝诊断](C:/Users/15077/.codex/artifacts/quadcontrol-covariance/delivery-d67955ce763d4405a928ac2be8d28764/prechange-diagnosis.json)
- [保留的起转 v2 原验收清单](C:/Users/15077/.codex/artifacts/quadcontrol-takeoff-startup/campaign-99c61cc56ee442ce8b9996b2af2098f0/manifest.json)
