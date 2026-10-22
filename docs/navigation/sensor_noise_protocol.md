# 传感器白噪声开发协议 V1

冻结日期：2026-10-21。参数及 12 次运行身份以
`configs/autonomy/sensor_noise_v1.json` 为准，首次飞行前保存源码和测试快照。
这是两张已有地图上的开发诊断，不是新一轮独立 G7 验收。

## 模型与范围

沿用 `p7v2_known_estimated_01` 和 `p7v2_observed_estimated_01` 的地图、目标、
完整起降任务、0.15 m/s 参考速度及全部门槛。每张地图测试以下五档，另各复现一次 low 档。
同地图各档使用相同标准正态随机序列，复现在新进程中使用相同种子。

| 档位 | 每轴位置修正标准差 m | 加速度噪声密度 m/s²/√Hz | 角速度噪声密度 rad/s/√Hz |
|---|---:|---:|---:|
| zero | 0 | 0 | 0 |
| low | 0.002 | 0.0005 | 0.00002 |
| medium | 0.005 | 0.001 | 0.00005 |
| high | 0.02 | 0.002 | 0.0001 |
| gps_scale | 0.5 | 0.002 | 0.0001 |

位置修正仍为 20 Hz 的局部 ENU 位置代理，IMU 为 200 Hz。前三个非零档位用于逐步
探查高精度辅助定位的兼容范围。gps_scale 为固定精度预算下的大误差诊断，
不是完整 GPS 接收机模型，也不要求成功飞行。理想航向修正、理想深度、静态地图、
已知零偏及 V2 理想扫描头假设仍保留；此次不增加偏置游走、时延、丢失、多路径或风扰动。

IMU 连续噪声密度 n 在时间窗 Δt 上产生 n/√Δt 的平均测量标准差，积分误差标准差为
n√Δt。相同误差样本同时进入当前角速度/比力和该时间窗的积分增量，避免瞬时测量有噪声
而积分仍完美。初始化样本按 5 ms 缩放，但不伪造初始化积分。三路独立 PCG64 随机流
分别用于陀螺、加速度和位置；不截断、不挑选种子、不因拒绝重采样。

参考 [Kalibr IMU noise model](https://github.com/ethz-asl/kalibr/wiki/IMU-Noise-Model)
的离散缩放，以及 [PX4 EKF 文档](https://docs.px4.io/main/en/advanced_config/tuning_the_ecl_ekf)
关于测量噪声和创新一致性的区分。本项目参数是预声明实验档位，不代表特定硬件标定值；
不复制第三方代码，也不声称实现了 PX4 EKF2。

```mermaid
flowchart LR
    accTitle: Seeded sensor noise data flow
    accDescr: The Python plant owns motion. Only simulated measurement packets receive noise before estimation. Independent logs audit truth and rejection without feeding truth back to control.
    plant[Python physical state] --> sensor[Ideal simulated measurements]
    sensor --> noise[Seeded white noise]
    noise --> estimator[Unchanged navigation estimator]
    estimator --> gate[Existing validity gates]
    gate --> controller[Existing controllers]
    controller --> plant
    plant --> audit[Independent physical audit]
    noise --> audit
```

## 验证与失败政策

原门槛保持：最小障碍净空 0.25 m、最大跟踪误差 0.10 m、最大速度 0.25 m/s、
单次规划/认证 2 s、估计位置误差最大 0.05 m，及原有其他估计/接触/控制门槛。
估计器协方差和创新拒绝阈值不调节。高斯分布无界，因此固定误差预算不是概率安全保证；
报告须保留估计误差越界、创新拒绝、建图认证拒绝及所有未完成任务。

零噪声两次完整飞行须与此前 V2 对应任务的物理状态摘要逐字节相同。
额外两次 low 档复现须与本轮对应主任务的物理状态摘要和终止原因一致。
独立重建每次噪声序列，使用实际测量包重新运行估计器，包括拒绝包；完整任务沿用
原连续净空、全频率状态摘要和接地停桨审计。失败任务仅审计已提交物理区间，
数值实验终止不等同于真实飞行器的悬停、返航或安全降落。

全部 12 次尝试进入报告，不用失败档位修改原 G7 结论，也不把诊断成功当作飞行成功。

## 运行入口

以下命令显式启动一轮新的开发尝试，使用新目录保存，保留已有结果：

```powershell
Set-Location 'E:\deepseekworks\QuadControl-Lab-v2-autonomy'
.venv\Scripts\python.exe -m tools.accept_sensor_noise --output-root 'C:\Users\15077\.codex\artifacts\quadcontrol-sensor-noise'
```

单独选择一个预声明任务可调用 `navigation.noise_development --case noise_observed_low`
并提供 `--output-root`；完整任务的独立证据审计由上面的批次入口执行。
