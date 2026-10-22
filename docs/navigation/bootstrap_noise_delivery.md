# 定位有噪声时的启动认证改进结果

日期：2026-10-21。状态：**BOOTSTRAP_FIXED_FULL_FLIGHT_GATES_FAILED**。

原观测地图中档噪声任务曾于 3.01 s 拒绝起飞。本轮在同地图、同噪声种子和原安全门槛下，
于 2.650 s 取得完整起飞认证并执行到降落停桨。但最大加速度
0.504267 m/s² 超过原 0.5 m/s² 门槛，因此该飞行仍为 FAILED。
三个中档种子均通过启动认证并执行到任务状态机 COMPLETED，其中一个通过全部物理门槛，
另一个也因加速度 0.502912 m/s² 超限而 FAILED。**本轮整体验收未通过。**
额外一次复现的物理状态、测量噪声摘要与失败原因完全一致。

| 任务 | 噪声种子 | 实际飞行状态 | 起飞批准时刻 s | 按冻结预期审计 |
|---|---:|---|---:|---|
| boot_known_medium | 20261021081 | COMPLETED | — | PASS |
| boot_observed_zero | 20261021082 | COMPLETED | 1.150 | PASS |
| boot_observed_low | 20261021082 | COMPLETED | 1.150 | PASS |
| boot_observed_medium | 20261021082 | FAILED | 2.650 | FAILED_EVIDENCE |
| boot_observed_high | 20261021082 | FAILED | — | PASS |
| boot_observed_gps_scale | 20261021082 | FAILED | — | PASS |
| boot_observed_medium_seed2 | 20261021083 | COMPLETED | 2.650 | PASS |
| boot_observed_medium_seed3 | 20261021084 | FAILED | 1.800 | FAILED_EVIDENCE |
| boot_observed_medium_repeat | 20261021082 | FAILED | 2.650 | FAILED_EVIDENCE |

8 个主任务中，4 个通过全部门槛，2 个执行到起降结束但加速度门槛失败，
另 2 个高噪声拒绝对照仍为 FAILED。
这些拒绝的原因、物理摘要和测量日志与旧结果完全一致；它们按预期通过拒绝回归，不能计作飞行成功。
额外复现不进入主任务分母。已知地图中档、观测地图零噪声对照与旧物理状态摘要一致。

## 改动与证据

新增可选的有界位姿视锥证明，旧协议保留原算法。新算法把初始车辆自由球固定在第一份
已接受位姿上，按之后中心的位移继续收缩先验；把六个零滚转观测的位移、相对旋转和
原 5 cm / 1° 误差预算纳入球面覆盖证明。先证明自由球，再认证完整起飞胶囊通道。
控制器、估计器、噪声生成与原有场景和速度均未修改。

原失败案例的新证明使用位置跨度 5.300 mm，
先验中心位移 8.467 mm；误差所需方向余量为
11.961178°，小于保留的 12.000000° 几何上限。
这项全空间覆盖证明替代固定 5 mm / 0.1° 跨度代理检查，没有改变物理安全门槛。

75 项针对性测试通过，包括扫描缺失、非零滚转证据、障碍体积深度下界过短、
位姿不确定度过大，以及禁止在新位姿重置初始自由球的拒绝测试。独立审计重建每条启动证明、
测量噪声、估计器及 1,236,635 个主任务 1 ms 物理区间。

执行到接地停桨的轨迹（含加速度门槛失败者）最小障碍净空 0.986993 m，
最大跟踪误差 0.040149 m，
最长规划/通道认证 0.037988 s。
门槛仍为 0.25 m、0.10 m 和 2 s，起飞等待仍为 3 s。
最大空中加速度 0.504267 m/s² 超过 0.5 m/s²，
该项继续判失败，没有改阈值或剔除近地样本。原案例峰值位于 2.722 s 起飞瞬间，
四个足垫法向支撑力均为零，垂向加速度约 −0.504267 m/s²。
诊断指向起飞推力建立与柔性接触释放的瞬态，后续需要单独改进该过程。

预先指定的原中档案例已制作实际 Unity 诊断回放，含起飞、导航、降落和状态机 COMPLETED；
显示位姿与源 CSV 一致。**源飞行的物理门槛仍为 FAILED，回放核对通过不代表飞行验收通过。**
[观看物理门槛失败案例的实际 Unity 诊断视频](E:/deepseekworks/QuadControl-Lab-v2-autonomy/results/autonomy/unity-acceptance-8f64ca1b4fe7430bb693e43c426c866e/video-export-04d04f84326c4a9f99309a9e2d1319a6/demonstration.mp4)。

## 结论范围

这是已有地图、三个中档噪声种子上的开发回归。保留独立 G7、旧噪声批次及全部失败记录。
范围仍为静态环境、局部位置白噪声代理、理想航向/深度、已知零偏和初始有效车辆包络球先验。
认证依赖已接受位姿满足原误差预算；高斯误差无界，不宣称无条件概率安全、普通 GPS、
动态障碍或真实硬件性能。较大噪声的估计器拒绝仍存在；启动认证已改进，
完整噪声飞行还需解决近地起飞瞬态超限。

开发入口为 `navigation.bootstrap_development --case boot_observed_medium --output-root <新目录>`；
全部冻结回归入口为 `tools.accept_bootstrap --output-root <新目录>`。
当前模型的整体验收失败会返回非零退出码，保留每次原始结果。

[冻结协议](E:/deepseekworks/QuadControl-Lab-v2-autonomy/docs/navigation/bootstrap_noise_protocol.md) ·
[完整数据与源码指纹](C:/Users/15077/.codex/artifacts/quadcontrol-bootstrap-noise/delivery-a0233a24d62b4a6ca100a692ec3a4fdd/report.json) · [原始批次](C:/Users/15077/.codex/artifacts/quadcontrol-bootstrap-noise/campaign-96ca405f3f0c4ae88c953ecd121ac4d7/manifest.json)
