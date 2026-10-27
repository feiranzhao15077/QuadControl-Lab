# 有界延迟定位融合交付

_2026-10-27 交付；物理回归完成于 2026-10-26，既有 L2 静态森林、0.18 m/s。_

---

## 📋 结果与变化

状态 **DELAYED_POSITION_FUSION_PASS**。20 ms 持续定位延迟在三个固定种子和一次重复中完成起飞、森林导航、接触降落和旋翼停机；重复状态与噪声摘要逐位一致。零延迟控制任务完整通过，全部物理状态摘要与历史 0.18 m/s 基线逐位一致。另两个探针分别因 100 ms 超出 40 ms 窗口和 200 ms 丢包超过原时效而拒绝，仍保留 FAILED，不能计作安全降落。

上一轮相同主种子、相同 20 ms 定位延迟在 60.020 s 被原严格估计器拒绝，见[原始传输交付](position_transport_delivery.md)。本轮显式启用独立的延迟融合组件，定位放回原采样时刻参与修正，再用历史 IMU/航向传播到当前控制时刻；没有将原采样时间改写成投递时间。旧模式仍严格拒绝延迟，旧协议及结果保留。

149 项相关测试通过。单元测试同时采用从初始化起的全历史时间顺序重算，逐位核对当前状态和完整协方差；物理审计采用另一套单锚点、全窗口重建，未导入运行时后缀快照重放类。七次任务故障前各 60,000 个物理区间均与历史匹配种子基线逐位一致。

## 🧪 七项冻结任务

|任务|种子|物理记录时长 s|实际分类|延迟定位处理次数|
|---|---:|---:|---|---:|
|`forest_l2_delayed_delay020`|20261021082|221.071|完整起降通过|3222|
|`forest_l2_delayed_delay020_repeat`|20261021082|221.071|完整起降通过|3222|
|`forest_l2_delayed_delay020_seed2`|20261021083|218.521|完整起降通过|3171|
|`forest_l2_delayed_delay020_seed3`|20261021084|217.271|完整起降通过|3146|
|`forest_l2_delayed_delay100`|20261021082|60.100|预期拒绝；未降落|0|
|`forest_l2_delayed_drop200`|20261021082|60.105|预期拒绝；未降落|0|
|`forest_l2_delayed_zero`|20261021082|221.051|完整起降通过|0|

上表处理次数包含通过时序重放、但按原 NIS 规则只预测而未修正的位置样本；不等同于全部接受。

完整飞行组最小连续净空 1.302655194 m、最大跟踪误差 0.058381550 m、最大物理速度 0.214664847 m/s、最大位置估计误差 0.008874215 m。各项通过原净空至少 0.25 m、跟踪至多 0.10 m、速度至多 0.25 m/s、位置估计误差至多 0.05 m，以及全部原姿态/速度/RMS、加速度、规划、起转接触降落停机门槛。[^protocol]

## 🔄 时间与数据边界

运行时保存至多 40 ms 的 IMU 边界和修正前状态，在延迟定位的原时刻修正，只重放受影响后缀。离线审计保留旧锚点和时间索引台账，每次重建整个窗口，逐包比较原噪声、原采样时间、投递、历史创新、当前状态与协方差对角线。短序列第三种全历史批量重算还验证零延迟、20 ms、40 ms 边界和已发出观察不可变。

原 Q/R/P0、NIS 16.27/10.83、有界单次创新拒绝和 150 ms 辅助定位时效不变。已接受定位的时效从原样本时间计算；被创新拒绝的定位不刷新时效。延迟组件只操作估计状态，不修改历史控制或真实物理轨迹，不使用审计真值作为反馈。

初始化仍要求静止先验与同步位置/航向。仅支持源时间递增、与保留 IMU 边界严格匹配的定位；不支持乱序、任意时间插值、IMU/航向延迟或窗口外样本。40 ms 是实现上限，此轮物理飞行只验证预声明的 20 ms。PX4 的缓存与融合时间轴是设计参考，本项目没有移植 PX4 EKF2。[^px4]

## 📏 拒绝与恢复边界

- `forest_l2_delayed_delay100`：60.100 s 拒绝，原因 `Position delay exceeds bounded replay horizon`；高度 2.498 m，最大旋翼转速 500.162 rad/s，原状态 FAILED，未降落停机。
- `forest_l2_delayed_drop200`：60.105 s 拒绝，原因 `Position or heading aiding is stale`；高度 2.498 m，最大旋翼转速 500.163 rad/s，原状态 FAILED，未降落停机。

独立审计重放出相同拒绝，核对 INVALID 锁定、已提交区间的物理门槛和拒绝之后无新控制或物理推进。这仍只是在仿真边界停止继续使用失效估计；定位失效后的安全悬停、物理降落和停机尚未实现。

## ▶️ Unity 与复现

预选 `forest_l2_delayed_delay020` 的实际 Unity 6000.3.15f1 完整回放通过：6,504 个显示状态、1,134 次场景修订，最大显示位置误差 3.65114793e-06 m；756 帧真实画面的视频来源与全片解码通过。已人工检查巡航、完成与调试层截图：自然森林、无人机、地图调试层均正常显示；完成帧为 221.071 s、COMPLETED，落地状态与原始记录一致。

此前 Unity 验收曾因许可证启动错误暂停。最终确认本机普通安装版 Hub 3.3.7 与商店版 3.21.3 并存，原链接交给了无登录授权的旧实例；已有账号与 Personal 许可证实际保存在商店版。切换正确 Hub、刷新既有许可证并修复当前用户链接关联后，Editor 恢复启动，再以新证据目录验收。旧失败尝试保留；本次恢复 Unity 验收时，直接沿用已通过的物理数据和冻结参数。

```powershell
.venv\Scripts\python.exe -m tools.accept_guarded_covariance --forest --forest-level 2 --delayed-position --workers 4 --output-root ./results/autonomy/delayed-position
$run = Get-Content results/autonomy/delayed_position_development.json -Raw | ConvertFrom-Json
.\tools\run_viewer.ps1 -Source $run.unity.source -Duration 221.071
```

历史基线原始物理记录是前缀与零延迟完整摘要比较的必要输入；新克隆需先准备匹配基线，只有摘要不能代替原始记录。

- [冻结机读协议](../../configs/autonomy/delayed_position_v1.json)与[跨机器摘要](../../results/autonomy/delayed_position_summary.json)
- [整轮报告](C:/Users/15077/.codex/artifacts/quadcontrol-delayed-position/campaign-3dad2caf96b34eeabe1929fd8e000283/delivery-report.json)、[任务清单](C:/Users/15077/.codex/artifacts/quadcontrol-delayed-position/campaign-3dad2caf96b34eeabe1929fd8e000283/manifest.json)、[测试记录](C:/Users/15077/.codex/artifacts/quadcontrol-delayed-position/campaign-3dad2caf96b34eeabe1929fd8e000283/unit-tests.xml)
- [独立传输计数与实际延迟核对](C:/Users/15077/.codex/artifacts/quadcontrol-delayed-position/campaign-3dad2caf96b34eeabe1929fd8e000283/delayed-count-audit.json)、[分析脚本](C:/Users/15077/.codex/artifacts/quadcontrol-delayed-position/campaign-3dad2caf96b34eeabe1929fd8e000283/delayed-count-producer.py)
- [实际完整视频](E:/deepseekworks/QuadControl-Lab-v2-autonomy/results/autonomy/unity-acceptance-41e86560bbac4e31b2a5c7d4c72e6380/video-export-89310286645c4fe7af19d6766fadeb65/demonstration.mp4)与[逐帧来源](E:/deepseekworks/QuadControl-Lab-v2-autonomy/results/autonomy/unity-acceptance-41e86560bbac4e31b2a5c7d4c72e6380/video-export-89310286645c4fe7af19d6766fadeb65/video-provenance.json)
- [巡航](E:/deepseekworks/QuadControl-Lab-v2-autonomy/results/autonomy/unity-acceptance-41e86560bbac4e31b2a5c7d4c72e6380/forest-flight.png)、[完成](E:/deepseekworks/QuadControl-Lab-v2-autonomy/results/autonomy/unity-acceptance-41e86560bbac4e31b2a5c7d4c72e6380/forest-completed.png)、[调试层](E:/deepseekworks/QuadControl-Lab-v2-autonomy/results/autonomy/unity-acceptance-41e86560bbac4e31b2a5c7d4c72e6380/forest-audit.png)截图

原始数据和视频保留本机，E/C 盘路径不是 GitHub 下载链接。仍假设理想航向/深度、已知零偏、24 视向扫描及一张静态森林图；未验证真实 GPS、复杂网络、风扰动、真实相机、实机或独立 G7。下一步应单独冻结定位失效后的物理恢复协议。

[^protocol]: [首个物理任务前冻结的协议](delayed_position_protocol.md)。
[^px4]: [PX4 官方 EKF2 融合时间轴](https://docs.px4.io/main/en/advanced_config/tuning_the_ecl_ekf)，2026-10-25 查阅。

## 📁 中断记录

先前一轮执行未留下完整任务结果：子结果仍为 RUNNING 或缺失，进程已退出，整轮证据状态 FAILED。原记录保留，未计为飞行通过；本轮在确认冻结源码完全一致后，按同一协议、种子和故障重新执行。没有据未完成结果替换参数。

- [原中断清单](C:/Users/15077/.codex/artifacts/quadcontrol-delayed-position/campaign-d004815f4b8448e981f0c5e9fbb785f1/manifest.json)，SHA-256 `dd56c5fd651ec17238688e53976a327e8a5d0ff6d8205ff2add97bd7f92d98b9`。
