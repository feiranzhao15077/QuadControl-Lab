# 定位传输延迟与短时丢包实验协议

_2026-10-25，首个物理任务前冻结；L2 既有静态森林、0.18 m/s。_

---

## 📋 目标与范围

验证本地 ENU 定位传输故障在当前估计器中的实际边界。保留原 L2 的 17 棵树/68 个实体、白噪声 IMU/定位、理想航向/深度、已知零偏、匹配 Q/R/P0、NIS 门槛和 0.15 s 辅助定位时效。控制器、动力学、几何、24 视向扫描、2 s 平滑起转及原物理门槛不变。

当前估计器要求定位样本与当前 IMU 时间一致，尚未实现延迟融合。此次不重写时间戳，也不实现回溯滤波。PX4 将传感器延迟建模与定位失效处理分开配置，作为本轮区分样本时间、投递时间和失效结论的参考。[^1]

## 🧪 冻结任务

所有故障在仿真时间 **60.0 s** 开始，位于正常起飞后的导航阶段。位置辅助生成周期为 0.05 s，IMU 为 0.005 s。任务如下：

|任务|种子|注入|预期|
|---|---:|---|---|
|forest_l2_transport_delay020|20261021082|从 60 s 起所有定位延迟 0.020 s|原时间戳被估计器拒绝，停止仿真|
|forest_l2_transport_drop200|20261021082|丢弃生成于 [60.0, 60.2) 的定位|超过原辅助定位时效后拒绝，停止仿真|
|forest_l2_transport_drop050|20261021082|丢弃生成于 [60.0, 60.05) 的一次定位|恢复定位并完成完整起降|
|forest_l2_transport_drop050_seed2|20261021083|同上|完整起降|
|forest_l2_transport_drop050_seed3|20261021084|同上|完整起降|
|forest_l2_transport_drop050_repeat|20261021082|同上|完整起降，状态及噪声摘要与主任务逐位一致|

按表顺序提交，至多四个任务进程并行；预计拒绝任务仍保留 FAILED 原始状态，不转写为完整飞行通过。预先指定 `forest_l2_transport_drop050` 为整组证据通过后的 Unity 成功回放源。

## 🔄 数据与独立审计

```mermaid
flowchart LR
    accTitle: Position sample and delivery provenance
    accDescr: Noise is generated before the position transport queue. Original sample times survive delivery. An independent list-based oracle reconstructs the runtime heap-based transport and replays the estimator.
    A["仿真传感器与固定种子噪声"] --> B["原始测量记录"]
    B --> C["只处理位置的丢包/延迟队列"]
    C --> D["保留样本时间的投递记录"]
    D --> E["原估计器与控制门槛"]
    B --> F["独立调度重建与估计器重放"]
    D --> F
    E --> G["完整飞行 或 估计器拒绝"]
    F --> G
```

噪声按原生成节奏先抽样再传输，丢包不改变随机数消费。运行时使用整数时钟与堆队列；审计使用独立的列表与时间域投递规则。逐包核对生成值、原时间戳、丢弃决定、投递值、队列深度，以及估计器状态、创新、拒绝和辅助定位时效。

所有任务的故障前 60,000 个物理区间必须与同种子的历史 0.18 m/s 基线逐位一致。该比较需要历史原始数据；跨机器只有摘要时应重新准备匹配基线数据，不能把摘要当原始记录。

完整飞行仍需通过原连续净空 ≥0.25 m、物理速度 ≤0.25 m/s、跟踪误差 ≤0.10 m、位置估计误差 ≤0.05 m、空中加速度 ≤0.50 m/s²、局部规划 ≥12、地图修订 ≥2 和全部原起降门槛。

预计拒绝任务单独重建已提交区间的净空、速度、跟踪、起转接触和估计误差，核对估计器锁为 INVALID、拒绝后无新控制或物理推进。**这只证明仿真边界停止继续使用失效估计，不证明实机安全悬停、降落或旋翼停机。** 不继续使用无效估计来制造安全降落结果。

## ▶️ 运行与报告

```powershell
.venv\Scripts\python.exe -m tools.accept_guarded_covariance --forest --forest-level 2 --position-transport --workers 4 --output-root ./results/autonomy/position-transport
```

[机读协议](../../configs/autonomy/position_transport_v1.json)冻结参数、固定种子和基线摘要 SHA-256。原始飞行、噪声、投递记录、失败和独立审计均保留。短丢包若失败，原样报告，不更换种子、缩短故障或放宽门槛。

这是固定时间窗口和既有地图上的开发验证，不是独立 G7、真实 GPS、完整网络模型、风扰动或实机验收。后续延迟补偿及定位失效后的物理恢复须另立协议。

[^1]: [PX4 EKF2 延迟与融合时间轴](https://docs.px4.io/main/en/advanced_config/tuning_the_ecl_ekf)、[PX4 位置失效保护](https://docs.px4.io/main/en/config/safety)，2026-10-25 查阅。
