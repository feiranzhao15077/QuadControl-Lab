# 有界延迟定位融合验证协议

_2026-10-25，首个物理任务前冻结；既有 L2 森林、0.18 m/s。_

---

## 📋 目标与实现边界

让原采样时间为 60.0 s、在 60.02 s 投递的定位参与历史时刻的修正，并将修正后的估计传播到当前控制时刻。参考 PX4 对测量缓存、融合时间轴和当前输出传播的区分；本实现是现有九维误差 EKF 的有界回退重放，未移植 PX4 的融合时间轴或输出预测器。[^1]

仅在新协议显式启用 `BOUNDED_POSITION_REPLAY_V1`，保留最近 40 ms 的 IMU 边界及修正前状态。原严格估计器、旧定位传输协议和已有失败记录保留。初始化仍要求同时间的位置、航向和静止先验。位置源时间必须递增并匹配留存边界；IMU、航向仍按时到达。不支持乱序位置、任意时间插值、IMU/航向延迟或大于 40 ms 的定位延迟。

## 🔄 估计与因果边界

```mermaid
sequenceDiagram
    accTitle: Bounded delayed position replay
    accDescr: A position arriving late corrects the retained historical boundary; stored IMU and heading packets propagate it back to the current time. Previously emitted control observations remain unchanged.
    participant transport as Position transport
    participant history as Bounded history
    participant filter as Original EKF
    participant control as Current control
    transport->>history: Deliver sample t at t + 20ms
    history->>filter: Restore state before boundary t
    filter->>filter: Propagate and correct at original t
    history->>filter: Replay IMU and heading through current time
    filter->>control: Emit current-time estimate once
```

不改写定位时间、不回写历史控制、不推进第二套真实动力学。原 IMU 积分、Q/R/P0、NIS 16.27/10.83、有界单次位置创新拒绝、150 ms 辅助定位时效均保留。拒绝的定位不更新已接受位置样本时间；延迟投递也不从投递时刻重新计算时效。每个重放区间仍检查正定性、有限状态和时效，无法重建时锁定 INVALID。

## 🧪 冻结任务与门槛

所有故障在 60.0 s 开始；IMU 200 Hz、位置 20 Hz，先生成原固定种子噪声再传输。森林仍为 17 棵树/68 实体，理想航向/深度、已知零偏和 24 视向扫描假设不变。

|任务|种子|传输|预期|
|---|---:|---|---|
|`forest_l2_delayed_delay020`|20261021082|60 s 后定位持续延迟 20 ms|完整起降|
|`forest_l2_delayed_delay020_seed2`|20261021083|同上|完整起降|
|`forest_l2_delayed_delay020_seed3`|20261021084|同上|完整起降|
|`forest_l2_delayed_delay020_repeat`|20261021082|同上|完整起降；状态和噪声摘要与主任务逐位一致|
|`forest_l2_delayed_zero`|20261021082|零延迟直通|完整起降；全部物理状态摘要与历史 0.18 m/s 基线逐位一致|
|`forest_l2_delayed_delay100`|20261021082|60 s 后定位持续延迟 100 ms|超出 40 ms 缓存窗口而拒绝；原物理状态 FAILED|
|`forest_l2_delayed_drop200`|20261021082|丢弃 [60.0,60.2) 的位置|原 150 ms 时效拒绝；原物理状态 FAILED|

完整起降须满足全部原门槛：连续净空 ≥0.25 m、物理速度 ≤0.25 m/s、跟踪误差 ≤0.10 m、位置估计误差 ≤0.05 m、空中加速度 ≤0.50 m/s²、局部规划 ≥12、地图修订 ≥2、原估计 RMS/姿态/速度与起转接触降落停机门槛。七次故障前各 60,000 个区间须与同种子历史基线逐位一致。固定种子和故障不得按结果替换，失败保留，不放宽门槛。

## 🔍 独立审计与交付

运行时从被修正的边界快照开始，只重放受影响后缀；离线审计保留单一旧锚点和按时间索引的测量台账，每次延迟到达重建整个窗口，不导入运行时重放类。单元测试再从初始化起对全部已到达测量做全历史时间顺序批量重算，逐位比较当前状态、完整协方差、已接受样本时间，并检查已返回观察不可变、40 ms 边界、重复/未来/错源/无边界测量、创新拒绝和原时效。

物理记录逐包保存采样/投递时间、重放区间数、历史创新与当前状态。审计独立重建原噪声和传输，再核对全轨迹、协方差、NIS、故障前前缀、零延迟完整摘要和重复摘要。预计拒绝仅审计已提交区间、INVALID 锁定及拒绝后无新控制/物理推进；停止仿真不是安全降落。

预选主任务 `forest_l2_delayed_delay020` 为全部证据通过后的实际 Unity 完整回放与视频来源。只报告实际获得的验收结果，不复用上一轮视频。此轮仍不包含失效后的物理恢复、真实 GPS、复杂网络、风扰动、实机或独立 G7。

```powershell
.venv\Scripts\python.exe -m tools.accept_guarded_covariance --forest --forest-level 2 --delayed-position --workers 4 --output-root ./results/autonomy/delayed-position
```

[机读协议](../../configs/autonomy/delayed_position_v1.json)冻结参数和依赖摘要。历史基线原始数据是前缀和完整摘要比较的必要输入；摘要本身不能替代原始记录。

[^1]: [PX4 EKF2 官方融合时间轴说明](https://docs.px4.io/main/en/advanced_config/tuning_the_ecl_ekf)，2026-10-25 查阅。
