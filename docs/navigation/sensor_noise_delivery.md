# GPS/IMU 白噪声第一轮开发结果

完成日期：2026-10-21。状态：**NOISE_DEVELOPMENT_CHARACTERIZED**，不是独立验收通过标记。

已完成全部 12 次预声明尝试：10 个主任务中 5 个完整起降，
2 次额外 low 档复现的状态摘要、噪声轨迹与终止原因完全相同。54 项针对性测试通过。
两次零噪声飞行与此前 V2 对应任务的状态摘要逐字节一致。

| 噪声档位 | 地图 | 飞行状态 | 已提交物理时长 s | 已接受估计最大位置误差 cm | 已接受估计最大姿态误差 ° |
|---|---|---|---:|---:|---:|
| zero | 已知 | COMPLETED | 180.400 | 0.000 | 0.000 |
| zero | 观测 | COMPLETED | 209.611 | 0.000 | 0.000 |
| low | 已知 | COMPLETED | 180.400 | 0.369 | 0.170 |
| low | 观测 | COMPLETED | 211.501 | 0.355 | 0.138 |
| medium | 已知 | COMPLETED | 180.400 | 0.917 | 0.418 |
| medium | 观测 | FAILED | 3.010 | 0.887 | 0.347 |
| high | 已知 | FAILED | 0.300 | 2.922 | 0.514 |
| high | 观测 | FAILED | 0.450 | 3.550 | 0.955 |
| gps_scale | 已知 | FAILED | 0.050 | 73.033 | 0.248 |
| gps_scale | 观测 | FAILED | 0.050 | 88.742 | 0.086 |

失败行中的误差只覆盖拒绝前已接受的估计，不能代表被拒绝的测量误差或完整任务性能。
额外复现不进入上表主任务分母。所有失败均保留：

- `noise_known_high`：NavigationEstimateRejected('Aiding innovation rejected: NIS=26.48036206699472')；终止前已提交 0.300 s。
- `noise_known_gps_scale`：NavigationEstimateRejected('Aiding innovation rejected: NIS=3065.8089445172677')；终止前已提交 0.050 s。
- `noise_observed_high`：NavigationEstimateRejected('Aiding innovation rejected: NIS=17.36732317637724')；终止前已提交 0.450 s。
- `noise_observed_gps_scale`：NavigationEstimateRejected('Aiding innovation rejected: NIS=9595.746592365023')；终止前已提交 0.050 s。
- `noise_observed_medium`：MissionTerminated('TAKEOFF_BOOTSTRAP_UNCERTIFIED')；终止前已提交 3.010 s。

中档观测地图的定位包可以进入估计器，但启动自由空间认证未通过：重建的
38 个完整 24 帧窗口里，最小估计位置跨度为
6.130 mm，高于原 5 mm 上限。
它在起飞前拒绝，巡航段数为零。下一步优先改进启动认证对定位不确定度的处理，
并明确估计器测量噪声配置，之后再推进定位丢失和风扰动。

已对主任务的 966,172 个 1 ms 已提交物理区间完成
状态摘要和连续净空核对，重新生成 193,241 个测量噪声包，
用实际测量重新运行估计器，并重现拒绝。物理状态仍由 Python 唯一推进。
完整任务另通过原有接地、停桨、跟踪、估计误差及建图审计；失败的部分轨迹不计为完整任务通过。

本轮保留原地图和 0.15 m/s 参考速度，没有调节控制器、估计器协方差、创新门槛、
0.25 m 净空或 0.10 m 跟踪误差门槛。噪声只进入测量边界，瞬时 IMU 与积分增量共享
同一时间窗误差；随机种子、所有失败和全部原始数据均保留。

模型限于独立高斯白噪声、20 Hz 局部 ENU 位置修正、200 Hz IMU，以及理想航向/深度和
已知零偏。毫米/厘米档是高精度辅助定位诊断；0.5 m 档只探查当前系统兼容性，
不代表完整 GPS、多路径、相关误差或真实硬件。每张地图仅一个独立种子，复现不是新样本。
高斯尾部无界，本结果不构成概率安全保证。

预先指定的观测地图 low 档通过实际 Unity 完整任务回放，位姿、时间、世界几何及测量点
与源数据一致，包含起飞、导航、降落和 COMPLETED。Viewer 源码没有修改。
[查看 low 档实际 Unity 视频](E:/deepseekworks/QuadControl-Lab-v2-autonomy/results/autonomy/unity-acceptance-527160f834764e2ab145596e362fce9b/video-export-9eae3bd53cf64fcabc574f8730c71689/demonstration.mp4)。
复用原地图，展示任务 ID 为 `noise_observed_low`；源 CSV 摘要见视频证据。
视频展示 Python 已提交的物理状态。

原批次汇总器读取旧基线结果时误用了顶层路径字段，导致两个零噪声结果的汇总状态失败。
原错误和原 manifest 均保留；另按正确的 `result.physical_manifest` 核对基线并生成本报告，
没有重跑飞行、改写物理日志或筛除失败。详见 report.json 中的 baseline_metadata_reconciliation。
全部任务及冻结源码核对结束后，只修正了未来汇总器的这处嵌套路径读取，并保存前后源码。

[冻结协议](E:/deepseekworks/QuadControl-Lab-v2-autonomy/docs/navigation/sensor_noise_protocol.md) ·
[全部结果及证据路径](C:/Users/15077/.codex/artifacts/quadcontrol-sensor-noise/delivery-1eb4f6c90d084eb9b46f59e05ff5c912/report.json) · [原始批次](C:/Users/15077/.codex/artifacts/quadcontrol-sensor-noise/campaign-a7aa27d712c24a2a95cf0554b43e13c7/manifest.json)
