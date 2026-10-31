# 起飞前目标与有序航点

2026-10-31。本增量让 Unity Viewer 在新仿真起飞前上传 1–4 个有序航点。
Python 仍独占物理状态、仿真时钟、估计、感知、规划和控制；Unity 输入目标并绘制已提交状态。

## 使用

```powershell
.\tools\run_live_mission_viewer.ps1 -ScreenedClearance
```

打开 `unity/QuadControlViewer/Assets/Scenes/Viewer.unity`，进入 Play Mode，点击
**Connect Python**。首个实际 1 ms 状态保持暂停，左侧 **PRESTART MISSION** 输入框每行一个
`east north up`（ENU，米）坐标。例如：

```text
-4 0 2.5
-5 0 2.5
```

点击 **Apply to new run**；等待提示任务已应用到新的暂停实验，然后点击 **Play**。
操作区在左侧滚动面板中。上例飞出 1 米再返回起点，最终在最后一个航点下方降落。
默认预设仍是原来的 L2 森林穿越任务，直接 Play 即执行预设。

本轮限制是固定 2.5 m 飞行平面、0.5 m 网格、水平坐标均在 ±8 m 内，航点数 1–4。
从固定巡航起点 `[-5,0,2.5]` 开始，各段直线距离之和须在 2–20 m 内；该值是路线长度的
下界，实际避障路径仍受原有累计 20 m 路径预算及 450 s 任务时限约束。
禁止重复相邻目标，也禁止把第一个航点设为起点。水平落点标记仅表示请求的位置。

编辑过的草稿会暂时禁用 Play；用 Apply 应用或 **Discard draft** 恢复当前已应用任务。
上传 ACK 仅表示已排队；只有收到带匹配请求编号的新 run，界面才显示已应用。
旧 run 的物理记录以 `INTERRUPTED` 保存，Viewer 记录以 `RESET_ABORTED` 保存。
第一次接受 Play 后，该 run 永久锁定目标，暂停也不能修改；要编辑须 Reset 创建新的暂停
实验。Reset 保留当前选择的任务，重新创建物理、估计器和地图实例。

## 准入与飞行边界

上传校验只处理字段、有限数值、网格、高度、范围、重复点和长度下界，不读取障碍物真值，
也不承诺可达。实际起飞、局部航段和降落仍使用已接受的估计状态、深度观测地图和原有
空间证书；精度不足、通道无法认证或累计预算耗尽仍可导致任务拒绝或失败。
各航点必须满足原导航器的位置、速度及停留门槛，才能按顺序切换；切换保留地图、
累计时间、路径长度和规划计数。最后一点通过原有降落和电机停机条件后才完成。

实现参考 [PX4 任务上传与可行性检查](https://docs.px4.io/main/en/flight_modes_mc/mission)
和 [RPG 控制器任务接口](https://github.com/uzh-rpg/rpg_quadrotor_control)。这里的参数准入、
逐段认证和正式物理执行是各自独立的边界，没有把上传成功当作飞行安全证书。

`navigation/operator_task.py` 通过新组合类扩展目标切换；冻结的导航器、控制器、动力学、
森林几何和原始研究协议不变。可选净空筛选继续保留原有精确判断。控制反馈仅为
`ESTIMATED`，Viewer 上的物理真值显示不参与导航。

## 复现与证据

```powershell
$env:OPENBLAS_NUM_THREADS='1'
$env:OMP_NUM_THREADS='1'
$env:MKL_NUM_THREADS='1'
.venv\Scripts\python.exe -m tools.accept_operator_task --output-root <新的证据目录>
```

协议为 `configs/autonomy/operator_task_v1.json`，实际 Editor 使用
`ViewerTaskAcceptance.Run`。每次生成独立目录，保存无效上传、合法应用、开始后锁定、
第一航点和降落截图，以及完整原始物理和显示日志。独立审计重算物理状态摘要、核对
Viewer/物理完整 CSV、逐个显示姿态和时间，并回查每个航点到达前连续 50 个控制观察及
原有深度地图、通道、起飞接触和电机证据。所有失败尝试保留。

该验收使用已有 L2 森林和固定含噪种子，短往返路线验证任务接口与顺序执行，不代替
原来的 10 m 森林穿越基准，不构成新的独立导航留出测试、实时性、风场、动态障碍或实机验证。
Viewer 断连仍不等同主任务指令租约失效。结果索引见
`results/autonomy/operator_task_summary.json`。

首轮实际 Editor 验收一次通过：两个目标在 51.75 s 与 70.25 s 依次到达，102.241 s 完成
降落，四垫接地，最终最大转速 0.01664 rad/s。102241 条完整物理姿态记录与 Viewer CSV
字节一致；5145 个实际显示帧均可关联已提交状态，最大显示位置误差约 2.64e-7 m。
深度地图独立重建 2045 次，连续净空审计覆盖全部物理步，最小下界 1.81239 m；原有
起飞和通道证据复核通过。2 次局部规划、2 m 累计参考路径保留原有预算。

原有完整协议中仅任务标识、目标、派生场景元数据和可选精确净空执行标识变化，嵌套
物理、估计、规划和任务门槛逐项一致。39 个相关 Python 测试通过，其中 24 个新增任务
单元案例、2 个新增实际首提交集成案例；C# 合约检查通过旧 501 帧及 6 轴案例。
运行时源码 ZIP 与审计时工作区逐文件 SHA 一致，原始中断记录保留。

本机原始目录：
`C:\Users\15077\.codex\artifacts\quadcontrol-operator-task\operator-task-c5113066940444ce8484bcaaea574351`。
结果摘要提交 Git，完整传感器/物理/Unity 日志与截图留在本机；新机器可用上述命令新建实验。
下一步先补齐新目标受阻与无法认证的拒绝案例，再扩展扰动条件。
