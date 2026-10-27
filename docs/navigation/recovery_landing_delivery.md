# 备用定位认证降落交付

_2026-10-27；静态 L2 森林，参考速度 0.18 m/s。_

---

## 📋 结果

状态 **SIMULATED_BACKUP_POSITION_LANDING_PASS**。主定位超时后，三组固定噪声和第一组重复均切换至模拟备用定位，先在原认证走廊内减速；稳定后收齐 24 个新深度视向，认证完整下降体积，再完成模拟接地与旋翼停机。原自主任务仍标记 FAILED，不将故障任务记作正常任务成功。

64 项相关测试、七项独立审计及 Unity 实际回放通过。第一组和重复的完整物理状态摘要逐位相同。七次试验故障前各 60,000 个物理区间与对应上一阶段结果逐位相同；添加地面箱体的试验不依赖此相同性作为准入条件。执行期间源码与试验前快照一致。

## 🧪 七项固定试验

| 试验 | 实际结果 | 最后时刻 s | 接触速度 m/s | 末旋翼 rad/s |
| --- | --- | ---: | ---: | ---: |
| `landing_seed1` | 认证下降，四支脚接触并停机；任务 FAILED | 91.591 | 0.020583 | 0.016634 |
| `landing_seed1_repeat` | 同上，物理状态逐位重复 | 91.591 | 0.020583 | 0.016634 |
| `landing_seed2` | 认证下降，四支脚接触并停机；任务 FAILED | 88.651 | 0.022271 | 0.016636 |
| `landing_seed3` | 认证下降，四支脚接触并停机；任务 FAILED | 88.841 | 0.023461 | 0.016641 |
| `blocked_landing` | 地面箱体使下降体积认证失败，未进入 LAND | 65.550 | — | 500.149 |
| `depth_lost_before_landing` | 深度过期后拒绝，未进入 LAND | 64.060 | — | 500.087 |
| `backup_lost_during_landing` | 下降中备用定位过期后拒绝，未接地 | 70.105 | — | 499.427 |

四次落地的独立保守净空下界不低于 1.416219 m；最大物理速度 0.213398 m/s、最大跟踪误差 0.085533 m、最大空中加速度 0.169142 m/s²。接触速度最高 0.023461 m/s，最大支脚穿透 0.001962 m，四个支脚均实际受力。所有均满足[预先冻结的门槛](recovery_landing_protocol.md)。

三项拒绝案例停止数值实验时飞机仍在空中；停止仿真不是持续悬停、物理降落或电机停机。下降中备用失效案例在 70.105 s 的物理速度约 0.0646 m/s，旋翼仍在转动。

## 🔍 审计与能力边界

审计按独立随机种子重建备用位置测量、重算备用滤波器，并依据时间戳和估计姿态重建深度观测地图、稳定后扫描和下降认证。对每个 1 ms 物理区间，另以位置到障碍盒距离的保守界及已记录的 RK4 曲线偏差界验证净空；接地与末旋翼另行检查。第一组降落逐条重算了 6,298 个备用估计和 1,832 次深度地图更新。

备用位置是高精度模拟测量，与主源共享 IMU 和理想航向；深度是理想模拟测量，地面为已知平面。风、传感器偏置、共同 IMU/航向故障、动态障碍、未知地形、真实 GPS/视觉和实机均未验证。

```mermaid
flowchart LR
    accTitle: Recovery landing evidence
    accDescr: Position failover leads through stopping and fresh measured-space certification to either a simulated landing or an explicit refusal; all original missions stay failed.
    loss["主位置失效"] --> stop["备用估计减速"]
    stop --> certificate{"稳定扫描及下降认证"}
    certificate -->|通过| landed["模拟接地与停机"]
    certificate -->|不通过| refusal["停止数值实验"]
    landed --> failed["原任务 FAILED"]
```

## ▶️ Unity 与复现

实际 Unity 6000.3.15f1 回放核对 2,699 个显示状态和 398 次场景修订，显示 LAND 与最终 FAILED。312 帧实际 Game 画面的视频通过逐帧来源核验和全片解码；终态截图显示高度约 0.118 m、速度接近零。

```powershell
.venv\Scripts\python.exe -m tools.accept_recovery_landing --workers 3 `
  --output-root <new-output-root> --baseline-root <previous-position-recovery-campaign>
.venv\Scripts\python.exe -m tools.accept_viewer --source <landing-trajectory.csv> --failed-mission --video
```

历史前缀审计需要原始物理记录，新克隆不能只用摘要替代。

- [机读协议](../../configs/autonomy/recovery_landing_v1.json)与[跨机器摘要](../../results/autonomy/recovery_landing_summary.json)。
- [本机试验清单](C:/Users/15077/.codex/artifacts/quadcontrol-recovery-landing/campaign-0a206469afeb4b54a50e18753a8d0afc/manifest.json)，同目录包含源码快照、七项任务及独立审计。
- [Unity 视频](E:/deepseekworks/QuadControl-Lab-v2-autonomy/results/autonomy/unity-acceptance-c6a401aa9a4d41bdb9735ff744a5df53/video-export-d3be19b16e024e78936dd484bc24a2bd/demonstration.mp4)、[视频来源](E:/deepseekworks/QuadControl-Lab-v2-autonomy/results/autonomy/unity-acceptance-c6a401aa9a4d41bdb9735ff744a5df53/video-export-d3be19b16e024e78936dd484bc24a2bd/video-provenance.json)、[终态截图](E:/deepseekworks/QuadControl-Lab-v2-autonomy/results/autonomy/unity-acceptance-c6a401aa9a4d41bdb9735ff744a5df53/forest-stopped.png)和[回放比较](E:/deepseekworks/QuadControl-Lab-v2-autonomy/results/autonomy/unity-acceptance-c6a401aa9a4d41bdb9735ff744a5df53/comparison.json)。

E/C 盘路径是本机证据，并非 GitHub 下载链接。
