# 定位有噪声时的启动空间认证 V1

2026-10-21 冻结。运行身份和噪声种子见 `configs/autonomy/bootstrap_noise_v1.json`。
保留上轮全部失败、源码和原始报告；新结果为开发回归，不替换独立 G7 或旧噪声批次。

## 改进范围

新增可选模型 `POSE_BOUNDED_SIX_CONE_V1`。旧协议继续使用原 5 mm / 0.1° 跨度门槛。
新模型用观测位姿与误差预算证明自由球，不截断噪声、不平均位姿、不增大等待时间，
不改变控制器、估计器、噪声生成或场景。先完成原来的 24 帧扫描；只用其中预先声明的
六个零滚转视锥证明六个立方体面方向的覆盖，其余滚转继续参与完整通道体积认证。

参考 [FASTER](https://github.com/mit-acl/faster) 仅在已知自由空间内建立安全路径的原则；
以下几何证明及代码为本项目实现，不直接移植其他规划器。

## 证明条件

设公共中心 c 为最近 view0 的已接受估计位置，车辆包络半径 b=0.35 m，位置误差预算
εp=0.05 m，姿态误差预算 εR=1°。保留原来“有效、无障碍的车辆包络球”初始先验；
先把这个先验固定在 t=0 第一份已接受深度位姿 p0，不能在后续位姿处重新假定自由空间。
设公共中心到 p0 的距离为 s，则它仅提供 c 周围半径 r0=b−εp−s 的内部自由球。
即使真实车辆移动，也不会凭新位置扩张初始先验。平地接触部分仍使用原已知支撑平面例外。

六个零滚转观测位置到 c 的最大距离为 d，它们的估计机体方向相对公共方向的最大转角为 α。
对于任意距 c 至少 r0 的点，观测平移和位置误差最多引入 asin((d+εp)/r0) 的方向偏差。
再加 α 和 εR，必须小于实际相机视锥相对 90° 立方体面锥的球面内缩角。

若 t=min(tan(FOVh/2),tan(FOVv/2))，该内缩角为
asin((t−1)/sqrt(3(1+t²)))。120° 相机得到约 12.200004°；仍沿用原来更保守的 12° 上限。
零滚转的选择是必要的：任意滚转矩形锥不能直接套用同一个内缩角。

只有以下条件同时成立，才添加公共自由球：

- 扫描完整，六个零滚转观测齐全，位置与姿态预算有限且非负。
- r0>d+εp，且 asin((d+εp)/r0)+α+εR < min(12°,实际内缩角)，留出数值守卫。
- 自由球半径 R=min(原半径上限，全部扫描的最小体积深度下界−原位姿余量−d)，
  R 至少覆盖原来的车辆、净空、跟踪与制动包络之和。

内部由车辆包络先验覆盖，外部每个方向由至少一个包含误差的视锥覆盖，径向距离由全部
像素体积下界保守约束。任何条件不成立均拒绝。添加自由球后，仍须用原八叉体积分割
证明完整起飞胶囊通道，才能进入 TAKEOFF。启动证明与起飞通道认证合计仍受 2 s 限制。
已接受估计必须在原 5 cm / 1° 模型预算内；高斯误差无界，本模型不提供无条件概率保证。

```mermaid
flowchart LR
    accTitle: Bounded pose startup certificate
    accDescr: Accepted measurement poses and conservative depth bounds must jointly prove a free sphere and a full takeoff corridor before the controller can command takeoff.
    scan[24 measurement frames] --> cone[Six zero-roll cone proof]
    pose[Original pose error budgets] --> cone
    prior[Valid vehicle sphere prior] --> cone
    cone --> sphere[Certified free sphere]
    sphere --> corridor[Full swept-volume certificate]
    corridor --> takeoff[Allow takeoff]
```

## 冻结回归

共 8 个主任务与 1 个额外复现：原观测地图 zero/low/medium、已知地图 medium 对照、
原观测地图 high/gps_scale 拒绝对照，及两个额外固定 medium 种子。原 medium 案例在旧方法下
于 3.01 s 拒绝起飞；新方法要求三个 medium 种子均完成完整起降。zero 观测对照和已知 medium
要求与旧物理摘要相同；high/gps_scale 要求拒绝原因、物理摘要与测量噪声日志均与旧结果相同。
额外 medium 复现在新进程中要求状态、噪声摘要和终止原因一致。

原净空 0.25 m、跟踪 0.10 m、速度 0.25 m/s、参考速度 0.15 m/s、规划 2 s、等待 3 s、
全程 450 s、路径 20 m 及全部估计和接地停桨门槛保持。审计重建每条启动证明、测量包、
估计器和全频率物理区间。首个原 medium 任务预先指定为 Unity 完整回放来源。
不根据结果更换任务或随机种子，所有失败进入报告。
