# 起飞推力建立开发结果：PASS_TAKEOFF_DEVELOPMENT

固定九次任务全部完成验收：六个主任务完整起飞、导航、降落、实际停机通过；两个高噪声任务按原原因拒绝且状态/噪声摘要与旧记录一致；一个额外重复任务逐位一致。91 项针对性测试通过。旧启动认证轮的两个加速度失败记录继续保留。

认证后使用固定 2 s 五次多项式将纯总推力从零升至 mg，地面参考保持不动、请求力矩为零，随后姿态及位置闭环接管原爬升曲线。起转阶段仍纳入原全部物理门槛，空中按原法向接触力定义，没有高度豁免、放宽 0.5 m/s² 阈值或修改地面/电机模型。

首次起转开发 v1 中，噪声姿态环在零总推力下请求非零力矩，分配器严格拒绝了负分量；该轮审计初始状态向量还少了一个分量。该轮全部九个尝试和原始源代码/配置保留。v2 只修正闭环接入顺序及审计向量，不改变固定 2 s 时长、噪声种子或物理门槛。7 s 起飞前缀仅作为局部预检，未计入这九次完整回归。

- 种子 20261021082：原 0.504267477979 → 本轮 0.070348733295 m/s²，完整物理门槛 COMPLETED。
- 种子 20261021083：原 0.492162442639 → 本轮 0.070793264908 m/s²，完整物理门槛 COMPLETED。
- 种子 20261021084：原 0.502912489134 → 本轮 0.070404042946 m/s²，完整物理门槛 COMPLETED。

|任务|种子|物理结果|峰值空中加速度 m/s²|验收|
|---|---:|---|---:|---|
|start_known_medium|20261021081|COMPLETED|0.462166536|原门槛通过|
|start_observed_zero|20261021082|COMPLETED|0.065249804|原门槛通过|
|start_observed_low|20261021082|COMPLETED|0.067444737|原门槛通过|
|start_observed_medium|20261021082|COMPLETED|0.070348733|原门槛通过|
|start_observed_high|20261021082|FAILED|—（未起飞）|原拒绝逐位复现|
|start_observed_gps_scale|20261021082|FAILED|—（未起飞）|原拒绝逐位复现|
|start_observed_medium_seed2|20261021083|COMPLETED|0.070793265|原门槛通过|
|start_observed_medium_seed3|20261021084|COMPLETED|0.070404043|原门槛通过|
|start_observed_medium_repeat|20261021082|COMPLETED|0.070348733|重复逐位一致|

六个完成的主任务中，最小表面净空 0.986992832 m，最大跟踪误差 0.043444519 m，最大实际空中加速度 0.462166536 m/s²。主任务共独立核验 1,254,675 个 1 ms 物理区间。每个噪声包和整个估计器均重放核验；启动证明、起转调度和全频率接触/加速度另行核验。68 个物理/控制/估计/噪声核心文件以及全部原配置摘要保持一致。

原中档种子是运行前指定的 Unity 演示对象，已通过完整物理验收。真实 Unity Play Mode 的完整任务回放、坐标比较及视频解码均通过，末态为 COMPLETED。画面仅使用 Python 已提交状态。

- [实际 Unity 视频](E:/deepseekworks/QuadControl-Lab-v2-autonomy/results/autonomy/unity-acceptance-c7e18b6096d249538cd5cee60458811b/video-export-66f7aadbb5a24fcfa6880e1944071822/demonstration.mp4)
- [视频来源与解码证据](E:/deepseekworks/QuadControl-Lab-v2-autonomy/results/autonomy/unity-acceptance-c7e18b6096d249538cd5cee60458811b/video-export-66f7aadbb5a24fcfa6880e1944071822/video-provenance.json)
- [九任务原始验收清单](C:/Users/15077/.codex/artifacts/quadcontrol-takeoff-startup/campaign-99c61cc56ee442ce8b9996b2af2098f0/manifest.json)
- [机器可读报告](C:/Users/15077/.codex/artifacts/quadcontrol-takeoff-startup/delivery-37881fe8364d451d9bda7cebe942d517/report.json)
- [本轮协议](C:/Users/15077/.codex/artifacts/quadcontrol-takeoff-startup/delivery-37881fe8364d451d9bda7cebe942d517/protocol.md)
- [旧失败验收清单](C:/Users/15077/.codex/artifacts/quadcontrol-bootstrap-noise/campaign-96ca405f3f0c4ae88c953ecd121ac4d7/manifest.json)
- [首次起转开发 v1 失败清单](C:/Users/15077/.codex/artifacts/quadcontrol-takeoff-startup/campaign-622dad77947245ef85fd8019c7c5e649/manifest.json)

本轮是现有静态地图、20 Hz 局部位置/200 Hz IMU 白噪声条件下的开发回归，仍使用理想航向和深度、已知零偏。两个高噪声任务仍然拒绝，因此不能声称高噪声、真实 GPS、独立新地图或实机鲁棒性验证通过。
