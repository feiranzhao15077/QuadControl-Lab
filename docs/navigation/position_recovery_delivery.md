# 备用定位减速与短时悬停交付

_2026-10-27；既有 L2 静态森林，0.18 m/s 参考速度。_

---

## 📋 结果

状态 **SIMULATED_BACKUP_POSITION_STOP_PASS**。主模拟定位在 60.0 s 中断后，三个固定噪声种子及第一组重复均在 60.105 s 切换到备用估计，并在先前经观测认证的走廊中减速、短时悬停。主估计器保持 INVALID；任务终止状态仍为 FAILED。两种备用位置也失效的故障探针在估计器拒绝后没有提交新物理区间或控制。

57 项相关测试、六项独立物理/估计审计及实际 Unity 失败任务回放通过。第一组与重复的完整物理状态摘要逐位相同；每项任务故障前 60,000 个物理区间与对应历史飞行逐位相同。代码与首个试验前的源码快照在整个试验期间一致。

## 🧪 六项固定试验

| 试验 | 预期与实际 | 末次物理时间 s | 停止位移 m | 实际末速度 m/s |
| --- | --- | ---: | ---: | ---: |
| `backup_stop_seed1` | 认证减速与悬停；任务 FAILED | 65.111 | 0.255609 | 0.008272 |
| `backup_stop_seed1_repeat` | 同上；与第一组物理状态摘要相同 | 65.111 | 0.255609 | 0.008272 |
| `backup_stop_seed2` | 认证减速与悬停；任务 FAILED | 65.111 | 0.240293 | 0.002695 |
| `backup_stop_seed3` | 认证减速与悬停；任务 FAILED | 65.111 | 0.243193 | 0.003451 |
| `both_position_sources_lost` | 60.105 s 拒绝；未切换、未悬停或降落 | 60.105 | — | 0.198016 |
| `backup_lost_after_switch` | 已切换后于 60.605 s 拒绝；未悬停或降落 | 60.605 | — | 0.192583 |

四次停止中，最小连续表面净空 1.416225 m，最大实际速度 0.213398 m/s，最大空中加速度 0.169142 m/s²，最大位置估计误差 0.008875 m。停止判定最迟在 64.948 s 完成，即 60.110 s 开始制动后 4.838 s。预先冻结的净空、速度、加速度、停止位移与停止时限均未放宽。[协议](position_recovery_protocol.md)记录具体门槛及实验限制。

审计按固定种子独立重建备用位置噪声和备用 EKF，逐条对比切换后的估计状态及协方差，并复核既有观测地图、连续碰撞、停止走廊、控制来源和故障前缀。每次成功停止重算了 1,002 条备用估计；切换后备用源失效的探针重算了 100 条。

## 🔄 观测与失败边界

备用定位是独立噪声的模拟三维位置测量，不是实际 GPS 或光流。主备估计共享 IMU 和理想航向；共同故障、定位偏置、风和动态障碍均未验证。测量生成和独立审计可读取模拟真值，估计器与控制器只接收明确标记的估计观测。主、备位置同时失效，以及切换后备用位置失效时，实验停在飞机仍在空中的位置，不能计为安全悬停或安全降落。

```mermaid
flowchart LR
    accTitle: Verified recovery boundary
    accDescr: A primary position timeout can trigger a certified stop when an independent simulated backup remains valid; losing both sources stops the numerical experiment while the vehicle is airborne.
    timeout["主位置超时"] --> backup{"备用定位可用"}
    backup -->|是| hover["认证走廊减速并短时悬停"]
    backup -->|否| refuse["拒绝新的控制与物理区间"]
    hover --> failed["任务保持 FAILED"]
```

短时悬停验证后也停止数值实验；没有验证持续悬停、下降走廊或物理降落。下一步须单独冻结备用定位条件下的下降和落地协议，先证明下降空间可由传感器观测认证，再验证接触与旋翼停机。

## ▶️ Unity 与复现

Unity 6000.3.15f1 实际回放验证了 1,924 个显示状态及 283 次场景修订，终态明确显示 FAILED。224 帧真实 Game 画面的视频通过逐帧来源核对和全片解码；人工检查终态截图中飞机仍在森林上空。首次 Unity 回放因 Unity Connect 令牌交换的证书错误判定失败，记录保留；未更改验收条件，重试后通过。

```powershell
.venv\Scripts\python.exe -m tools.accept_position_recovery --workers 3 `
  --output-root <new-output-root> --baseline-root <previous-delayed-position-campaign>
.venv\Scripts\python.exe -m tools.accept_viewer --source <backup-stop-trajectory.csv> --failed-mission --video
```

新克隆需要先准备对应的历史原始物理记录；摘要不能代替前缀比较数据。

- [机读协议](../../configs/autonomy/position_recovery_v1.json)与[跨机器摘要](../../results/autonomy/position_recovery_summary.json)。
- [本机完整试验清单](C:/Users/15077/.codex/artifacts/quadcontrol-position-recovery/campaign-f3506eb4e9bb414c98067d701f38188c/manifest.json)，同目录保留源码快照、全部任务与独立审计。
- [Unity 视频](E:/deepseekworks/QuadControl-Lab-v2-autonomy/results/autonomy/unity-acceptance-cf218d094bec4982a27bc27b2c2551d2/video-export-8eceb07671f14d3fa7a4a802a3c87c78/demonstration.mp4)、[视频来源](E:/deepseekworks/QuadControl-Lab-v2-autonomy/results/autonomy/unity-acceptance-cf218d094bec4982a27bc27b2c2551d2/video-export-8eceb07671f14d3fa7a4a802a3c87c78/video-provenance.json)和[终态截图](E:/deepseekworks/QuadControl-Lab-v2-autonomy/results/autonomy/unity-acceptance-cf218d094bec4982a27bc27b2c2551d2/forest-stopped.png)。
- [首次 Unity 失败记录](E:/deepseekworks/QuadControl-Lab-v2-autonomy/results/autonomy/unity-acceptance-42a9371c61bd450b968b74422ed09b7c/unity-verdict.json)和[重试比较结果](E:/deepseekworks/QuadControl-Lab-v2-autonomy/results/autonomy/unity-acceptance-cf218d094bec4982a27bc27b2c2551d2/comparison.json)。

E/C 盘路径是本机证据，不能作为 GitHub 上的下载链接。
