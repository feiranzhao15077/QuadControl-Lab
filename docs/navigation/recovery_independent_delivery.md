# 新布局故障恢复独立验收交付

_2026-10-28；接受模型为 `2e7a7fb`，参考速度 0.18 m/s。_

## 📋 结论

**INDEPENDENT_RECOVERY_ACCEPTANCE_PASS**：预先冻结的 11 项物理试验全部通过独立证据审计，
包括 9 次认证降落（含一次确定性重复）和 2 次预期拒绝。
三种树木布局、起终点、噪声种子、主定位失效时刻与组合均未用于上一阶段开发。
本轮没有试飞后重选场景、修改模型、调整门槛或重跑物理试验。
完整重复的物理状态摘要逐位相同，执行期间源码与试验前归档一致。

这是同一开阔走廊生成器族内的有限独立验收：不规则 17 棵树/68 个静态实体、
固定巡航高度、模拟高精度位置、共享 IMU、理想航向/深度与已知平面地面。
不能据此推算任意森林的成功率、统计可靠性、G7 或实机能力。

## 🧪 冻结场景与实际结果

新东西向起终点为 (-5.5,1.5)→(4.5,1.5)，南北向为
(-1.5,-5.5)→(-1.5,4.5)，斜向为 (5,-2)→(-4,1) m。
三项布局使用独立 PCG64 种子 20261028311–313；新主定位失效时刻为 38/53 s。
完整几何、噪声种子及其他故障组合在[冻结协议](recovery_independent_protocol.md)和
[机读配置](../../configs/autonomy/recovery_independent_v1.json)中声明。

| 任务 | 实际结果 | 末时刻 s | 接地支脚 / 末旋翼 rad/s |
| --- | --- | ---: | ---: |
| `independent_1_38` | 新东西向，主定位失效后降落 | 68.891 | 4 / 0.016643 |
| `independent_1_38_repeat` | 完整物理状态逐位重复 | 68.891 | 4 / 0.016643 |
| `independent_1_53` | 新东西向，后时刻失效后降落 | 81.791 | 4 / 0.016635 |
| `independent_2_38` | 新南北向，失效后降落 | 68.291 | 4 / 0.016641 |
| `independent_2_53` | 新南北向，后时刻失效后降落 | 81.281 | 4 / 0.016634 |
| `independent_3_38` | 新斜向，失效后降落 | 66.281 | 4 / 0.009959 |
| `independent_3_53` | 新斜向，后时刻失效后降落；预选 Unity 来源 | 81.351 | 4 / 0.016643 |
| `independent_secondary_hover` | 已在故障 HOVER 时切换备用，保持原故障后降落 | 64.691 | 4 / 0.016641 |
| `independent_secondary_land` | 已在故障 LAND 时切换备用，保持参考后降落 | 64.691 | 4 / 0.016635 |
| `independent_depth_loss` | 深度过期后拒绝，未进入 LAND | 42.060 | 0 / 500.147 |
| `independent_backup_loss` | 下降中备用定位过期后拒绝，未接地 | 49.105 | 0 / 499.492 |

九次降落的独立保守净空下界不低于约 1.73006 m。最大物理速度 0.209518 m/s、
跟踪误差 0.070933 m、空中加速度 0.166972 m/s²、位置估计误差 0.011166 m；
最大接触速度 0.024867 m/s、支脚穿透 0.001962 m、末旋翼 0.016643 rad/s。
所有均满足原有门槛，未放宽 0.25 m 净空、0.25 m/s 速度、0.10 m 跟踪等限制。

每一项都在主定位失效前进入过 NAVIGATE。两项拒绝均发生在下一控制和物理提交之前；
数值试验停止时飞机仍在空中、旋翼仍在转动，未将它们记为降落。
所有原自主故障任务仍为 **FAILED**，包括九次完成安全降落的任务。
验收 PASS 表示预先要求的故障响应得到证据支持，不表示原任务完成了目的地飞行。

## 🔍 模型、审计和测试

接受模型及依赖的字节 SHA-256 与已发布版本匹配。新增代码只组合新场景并分派审计，
直接复用 `RevisedLandingMission`；控制器、滤波器、物理积分、传感器噪声幅度、
认证模型和安全门槛保持原值。初始空域预检只验证输入与静态观测起飞，未执行试验飞行。

审计按原始记录重建备用测量及估计、深度/姿态地图和完整体积证书，逐区间核验
净空、实际模拟接触与末旋翼，检查刹停控制包络、原轨迹末段多项式、来源新鲜度和
第二故障时序。新世界没有旧轨迹前缀可比，摘要明确记录 0 个历史前缀比较区间。
确定性重复直接比较完整原始物理状态摘要。

80 项选定的输入、模型、恢复、导航和安全测试全部通过，Ruff 通过。
审计接口兼容复核也通过：旧版下降中第二故障的原记录仍可重建接地及停机。
源码、配置、协议、审计和测试在首次物理运行前归档，全部试验未改动归档源文件。

```mermaid
flowchart LR
    accTitle: 新布局独立验收结果
    accDescr: 三种新布局及新的故障组合在冻结模型下产生九次认证降落和两次预期拒绝，十一项证据通过，但所有原故障任务仍为失败。
    frozen[冻结的新输入与既有模型] --> landing[九次认证降落，含重复]
    frozen --> refusal[两次预期拒绝]
    landing --> evidence[十一项证据 PASS]
    refusal --> evidence
    evidence --> mission[原故障任务仍 FAILED]
```

## ▶️ Unity 与证据索引

预选来源始终为 `independent_3_53`。第一次实际 Unity 回放因 Unity Connect 的
TLS 证书校验错误判定 FAIL；许可检查已通过，错误、日志和首份结论均保留。
对同一原始来源重试一次后，实际 Editor 6000.3.15f1 验收 PASS，未关闭 TLS 或过滤错误。
这是渲染层重试，11 项物理试验均只执行一次。

通过的回放核对 501 个历史夹具、2,432 个显示状态和 446 次场景修订，最大显示
位置误差约 3.66 μm。实际 Game 画面的 279 帧视频通过完整来源核验和全片解码，
终态显示 81.351 s、中心高度约 0.118 m、速度近零和预期的任务 FAILED。

- [本机视频](E:/deepseekworks/QuadControl-Lab-v2-autonomy/results/autonomy/unity-acceptance-0c52712ad4214b0481eccc0d5f33d23e/video-export-46ca08f9a8014807952e187ebd4174ea/demonstration.mp4)、[视频来源](E:/deepseekworks/QuadControl-Lab-v2-autonomy/results/autonomy/unity-acceptance-0c52712ad4214b0481eccc0d5f33d23e/video-export-46ca08f9a8014807952e187ebd4174ea/video-provenance.json)、[终态截图](E:/deepseekworks/QuadControl-Lab-v2-autonomy/results/autonomy/unity-acceptance-0c52712ad4214b0481eccc0d5f33d23e/forest-stopped.png)。
- [本机物理试验清单](C:/Users/15077/.codex/artifacts/quadcontrol-recovery-independent/campaign-ccbe6693587c44779f8a480d61cb8685/manifest.json)，同目录保存 `source.zip`、十一项原始试验和独立审计。
- [首份 Unity 失败结论](E:/deepseekworks/QuadControl-Lab-v2-autonomy/results/autonomy/unity-acceptance-578d5f5a068342a8a9c3f58a18a77290/unity-verdict.json)、[同源重试比较](E:/deepseekworks/QuadControl-Lab-v2-autonomy/results/autonomy/unity-acceptance-0c52712ad4214b0481eccc0d5f33d23e/comparison.json)。
- [跨机器结果摘要](../../results/autonomy/recovery_independent_summary.json)，记录两次渲染尝试及原始证据 SHA-256。

上述 C/E 盘原始证据是本机文件，不随 GitHub 上传。本轮用例在验收后成为回归数据，
若后续调试使用它们，新独立验收需要另外预留输入。
尚未验证传感器偏置、真实深度误差、风、未知地形、动态障碍、真实 GPS/视觉或实机。
