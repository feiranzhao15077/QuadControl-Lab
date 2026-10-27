# 定位延迟与短时丢包验证交付

_2026-10-25，L2 既有静态森林、0.18 m/s、固定白噪声与传输故障。_

---

## 📋 实际结论

状态 **POSITION_TRANSPORT_CHARACTERIZATION_PASS**，表示六个预声明任务的证据和预期分类通过，不能解释为六次完整飞行。三个固定噪声种子及一次重复在 60 s 丢失一次定位（50 ms 窗口）后均恢复并完成起降；重复状态及噪声摘要逐位一致。另两个主种子探针分别展示 20 ms 延迟和 200 ms 丢包触发原估计器拒绝，原始物理状态仍为 FAILED，未转写为完整飞行通过。

134 项相关测试通过；独立重建全部噪声、投递与估计器轨迹及 997,959 个已提交物理区间。六次故障前各 60,000 个区间均与对应历史基线逐位一致。短丢包主任务的真实 Unity 完整回放和视频通过。

## 🧪 六次任务

|任务|噪声种子|物理记录时长 s|实际分类|有界位置创新拒绝次数|
|---|---:|---:|---|---:|
|forest_l2_transport_delay020|20261021082|60.020|预计拒绝；未降落|1|
|forest_l2_transport_drop050|20261021082|221.051|完整起降通过|4|
|forest_l2_transport_drop050_repeat|20261021082|221.051|完整起降通过|4|
|forest_l2_transport_drop050_seed2|20261021083|218.491|完整起降通过|3|
|forest_l2_transport_drop050_seed3|20261021084|217.241|完整起降通过|4|
|forest_l2_transport_drop200|20261021082|60.105|预计拒绝；未降落|1|

50 ms 窗口丢弃的是生成于 [60.0, 60.05) 的一次位置辅助；IMU、理想航向和深度仍按原节奏提供。噪声先生成再经过传输，丢包不跳过随机数抽样，不把零误差伪装成缺测。原测量时间保留，延迟样本没有改成投递时间。

完整飞行组最小连续表面净空 1.302735536 m、最大跟踪误差 0.058347765 m、最大物理速度 0.214548303 m/s。各项均满足原净空至少 0.25 m、跟踪至多 0.10 m、速度至多 0.25 m/s，以及估计误差、空中加速度、规划、起转、接触、降落与停机门槛。[^protocol]

## 📏 拒绝与物理恢复边界

- `forest_l2_transport_delay020`：在 60.020 s 由原规则拒绝，原因 `Position aiding timestamp is stale or repeated`。终止时高度 2.498 m，最大旋翼转速 500.214 rad/s，未完成接触降落或停机。
- `forest_l2_transport_drop200`：在 60.105 s 由原规则拒绝，原因 `Position or heading aiding is stale`。终止时高度 2.498 m，最大旋翼转速 500.163 rad/s，未完成接触降落或停机。

辅助定位时效从最后一个已接受样本的时间计算，不从丢包开始时重新计时。两次均独立重放出相同拒绝，确认估计器锁为 INVALID，拒绝之后没有新的控制命令或物理推进，已提交区间也通过净空、速度、跟踪和估计误差检查。这证明当前仿真边界停止继续使用失效估计；**不证明定位失效后的安全悬停、物理降落或停机**。此处仍需后续开发，不能把停止仿真当作真实飞行恢复。

20 ms 延迟仍被严格同时间戳规则拒绝，说明当前估计器尚不支持真正的延迟融合。短丢包期间继续用当前 IMU 预测；延迟观测则需要按历史时刻融合并传播到当前，现有滤波器尚无这一机制。后续应单独冻结延迟补偿和失效恢复协议，不放宽原 NIS 或时效门槛，也不通过改写时间戳绕过它们。

## 🔍 独立证据与 Unity

运行时以整数 IMU 时钟和堆队列调度位置投递；审计以独立列表与时间域规则重建。逐包检查生成值、样本时间、丢弃决定、投递值、队列深度，再重放原估计器及创新决策。额外投递计数审计确认原位置生成周期仍为 20 Hz，四个短丢包任务各实际丢弃 60.0 s 的一条定位；长丢包在拒绝前实际丢弃 60.0、60.05、60.1 s 三条；延迟样本生成于 60.0 s、投递于 60.02 s，时间戳未改。完整起降、部分轨迹拒绝和故障前历史前缀分别检查，分类保持独立。

Unity 6000.3.15f1 实际进入 Play Mode，用预选 `forest_l2_transport_drop050` 记录核对 6,518 个显示状态、6,518 个森林状态和 1,123 次场景修订。最大位置显示误差 3.65114793e-06 m；完整任务各阶段、自然外观和调试层通过。753 张真实画面帧生成完整视频，逐帧来源与全片解码通过。已人工检查巡航、完成和调试层三张截图：森林与无人机正常显示，完成帧为 221.051 s、COMPLETED，调试层切换正确。

首次 Unity 验收因桌面无法激活而按用户要求暂停，保留原中断记录；恢复桌面后以新证据目录重新验收，激活编辑器后确认状态编号持续增长，再进行完整回放。中断尝试没有计为通过，也未重跑或更换 Python 物理任务。

## ▶️ 重现与索引

```powershell
.venv\Scripts\python.exe -m tools.accept_guarded_covariance --forest --forest-level 2 --position-transport --workers 4 --output-root ./results/autonomy/position-transport
$run = Get-Content results/autonomy/position_transport_development.json -Raw | ConvertFrom-Json
.\tools\run_viewer.ps1 -Source $run.unity.source -Duration 221.051
```

打开 Unity Viewer 并进入 Play Mode，点击 **Connect Python**、**Play**。历史前缀对比需已有[速度实验基线](guarded_forest_speed_delivery.md)的原始物理数据；只有摘要不能替代它。新克隆应先准备匹配的基线记录。

- [冻结机读协议](../../configs/autonomy/position_transport_v1.json)
- [跨机器可读摘要](../../results/autonomy/position_transport_summary.json)
- [整轮报告](C:/Users/15077/.codex/artifacts/quadcontrol-position-transport/campaign-ab011033f0344516b48db4913e5a029c/delivery-report.json)与[任务清单](C:/Users/15077/.codex/artifacts/quadcontrol-position-transport/campaign-ab011033f0344516b48db4913e5a029c/manifest.json)
- [134 项测试记录](C:/Users/15077/.codex/artifacts/quadcontrol-position-transport/campaign-ab011033f0344516b48db4913e5a029c/unit-tests.xml)
- [实际投递次数与原生成周期核对](C:/Users/15077/.codex/artifacts/quadcontrol-position-transport/campaign-ab011033f0344516b48db4913e5a029c/transport-count-audit.json)及其[独立分析脚本](C:/Users/15077/.codex/artifacts/quadcontrol-position-transport/campaign-ab011033f0344516b48db4913e5a029c/transport-count-producer.py)
- [短丢包主任务完整视频](E:/deepseekworks/QuadControl-Lab-v2-autonomy/results/autonomy/unity-acceptance-74432ade13584495bf0c3b28ce0d1786/video-export-c1ecd0cced6b485e84b4fbee4175ac93/demonstration.mp4)与[逐帧来源/解码记录](E:/deepseekworks/QuadControl-Lab-v2-autonomy/results/autonomy/unity-acceptance-74432ade13584495bf0c3b28ce0d1786/video-export-c1ecd0cced6b485e84b4fbee4175ac93/video-provenance.json)
- [巡航](E:/deepseekworks/QuadControl-Lab-v2-autonomy/results/autonomy/unity-acceptance-74432ade13584495bf0c3b28ce0d1786/forest-flight.png)、[完成](E:/deepseekworks/QuadControl-Lab-v2-autonomy/results/autonomy/unity-acceptance-74432ade13584495bf0c3b28ce0d1786/forest-completed.png)、[调试层](E:/deepseekworks/QuadControl-Lab-v2-autonomy/results/autonomy/unity-acceptance-74432ade13584495bf0c3b28ce0d1786/forest-audit.png)截图

原始 FAILED 轨迹、测量、投递记录、源快照和视频保留本机；E/C 盘路径不是 GitHub 下载链接。原基线及历史失败保留。仍假设理想航向/深度、已知零偏，未验证真实 GPS、复杂网络、风扰动、真实相机或实机；不构成独立 G7。

[^protocol]: [首个物理任务前冻结的实验协议](position_transport_protocol.md)。

后续有界延迟融合已单独验证，见[延迟融合交付](delayed_position_delivery.md)。本页保留原严格模式的拒绝边界和原始结果。
