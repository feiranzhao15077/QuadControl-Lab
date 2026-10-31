# Unity 正在执行的自主飞行

本入口直接运行既有 `forest_l2_medium` 含噪 L2 森林任务。Python 每次生成新的模拟
IMU、位置和航向观测，运行估计、观测地图、局部规划、控制及正式动力学，再把已提交
状态发送给 Unity。它不读取历史 `trajectory.csv` 来推动飞机。

## 操作

在仓库根目录执行：

```powershell
.\tools\run_live_mission_viewer.ps1
```

打开 `unity/QuadControlViewer/Assets/Scenes/Viewer.unity` 并进入 Play Mode，点击
**Connect Python → Play**。默认端口 5057；脚本支持 `-Port` 和 `-Autoplay`。
本模式不需要历史原始飞行文件，新克隆可在安装 Python 依赖后直接计算。

画面顶部明确显示 `LIVE AUTONOMOUS FLIGHT` 和当前任务阶段。飞机、森林与观测地图
来自同一个 Python 任务；渲染机体采用物理真值，控制反馈仍是 ESTIMATED。
首帧是正式任务真实提交的第一个 1 ms 状态，不制造初始姿态占位。

- **Play**：恢复 Python 仿真时钟，依次执行自主起飞、避障、到达、降落与停机。
- **Pause**：在已提交边界暂停整个数值仿真；物理、传感器时间和任务租约一起暂停，
  Unity 帧和状态心跳继续刷新。
- **Reset run**：显式中断数值实验并保留全部记录，重新创建地图、任务、控制器、
  估计器及独立运行身份。新任务默认暂停；这不是空中重置实物飞控。

断连后 Viewer 保持最后姿态并标记连接状态，Python 任务继续运行。Viewer 遥测连接
与现有模拟任务指令租约是两条不同接口，断连不会自动触发紧急降落。
实际计算速度取决于本机 CPU 和绘制负载，可能慢于仿真时间。

记录传感器的监测重建与实时飞行是不同模式。本实时入口不激活该旁路，重建按钮
保持禁用；不能用监测重建去重置实时飞机或主估计器。

## 失败与证据

正式任务必须通过原有物理、估计、规划、净空、接地和旋翼停机门槛后，服务才发送
COMPLETED。返回或抛出的任务失败会保留为 FAILED，保持最后已提交状态并显示原因；
即使首个物理状态尚未产生，也只发送无姿态的失败通知，不伪造飞机状态。可以显式
Reset 创建新数值实验。新会话及嵌套物理记录位于 `results/autonomy/viewer/viewer-*`。

当前只提供此前通过的 17 棵树 L2 固定任务和中噪声种子，目标、速度、噪声和控制器
门槛不因可视化改变。完整运行仍受理想深度/航向、已知零偏、模拟局部位置、静态
障碍和已知地面等假设限制。本功能不等于真实 GNSS、相机、硬实时或实机验证。

独立运行实际 Editor 验收：

```powershell
$env:OPENBLAS_NUM_THREADS='1'
$env:OMP_NUM_THREADS='1'
$env:MKL_NUM_THREADS='1'
.venv\Scripts\python.exe -m tools.accept_live_mission_viewer --output-root <新的证据根目录>
```

机器无默认 Editor 路径时增加 `--editor <Unity.exe路径>`。验收会实际触发按钮，
保留一次预定重置中断和一次完整飞行，记录实际 Player 帧、源姿态、绘制姿态、
场景摘要与阶段截图；独立核对完整物理摘要与旧同种子任务是否逐位一致。
验收前声明与显示门槛见 `configs/autonomy/live_mission_viewer_v1.json`。

## 首次实际联调记录

第一次完整实时飞行正常完成，仿真时间 255.851 s，共 255,851 个物理提交；全部物理
状态摘要与旧 `forest_l2_medium` 基线逐位一致，显示日志与正式物理日志的完整姿态
CSV 字节相同。末态四个接触支脚受力，最大旋翼速度 0.009964495 rad/s，机体速度
约 0.000001816 m/s。控制边界没有真值回退。

四项按钮/任务阶段检查均通过，但 Editor 后台 Unity Connect 服务发生一次 TLS
令牌交换异常，故原始 `unity-live-verdict.json` 保持 **FAIL**。没有把这个记录改为
通过。首次数据诊断单独核对了 12,991 个显示状态：最大位置绘制误差约
2.6384e-7 m，最大姿态绘制误差约 9.3571e-10 rad。

首轮完整物理计算墙钟约 1078.781 s，对应约 0.237 倍实时速度；这是本机、同一
既有场景与 Editor 同时运行的一次测量，不是通用性能保证。计算性能测量因此列为
下一阶段工作；不以提高飞机速度、放宽门槛或跳过物理步骤替代。

## 同源复验与只读审计修正

第二次使用相同源码、同一任务和噪声种子。只在新进程环境中移除继承的
`SSL_CERT_FILE` 与 `__CONDA_OPENSSL_CERT_FILE_SET`；证书验证保持启用，没有修改
系统信任或账户配置。该次未出现云服务异常，但单次对比不能独立证明根因。
实际 Editor 检查为 **PASS**，READY、TAKEOFF、HOVER、NAVIGATE、REPLAN、LAND、
COMPLETED 均被实际观察到，完整物理摘要仍与原基线逐位一致。

外围审计随后因时间戳浮点严格相等而失败：例如 Unity JSON 中的 `0.141` 与
Python 时钟的 `0.14100000000000001` 只差一个浮点末位。原始外围失败保持不变。
关闭后、修改只读审计器前，已核对全部工作区运行源码与原始快照字节一致，并保存
`runtime-source-close-review.json`。随后只修正审计器，使用 1e-12 s 序列化容差，
比已有 Viewer 的 1e-6 s 显示时钟门槛更严格；物理时钟、传感器、控制器及所有
物理/数值验收门槛均未改变。没有为此再次运行飞机。

独立只读复审核对 12,964 个实际显示状态及 1,189 个地图修订，最大显示位置误差
2.6384e-7 m，姿态误差 9.3571e-10 rad，时间序列化误差 2.8422e-14 s。完整显示与
物理姿态 CSV 字节相同。数学结果、接地和停机结果与首次相同；第二次墙钟约
1068.985 s。归档源码、关闭核对及每份清单/源码 ZIP 摘要均验证通过。

汇总状态是 **LIVE_ESTIMATED_FOREST_VIEWER_POSTAUDIT_PASS**，原始首次 Editor FAIL
和第二次外围审计 FAIL 均未替换。两次验收各有一次预定重置中断和一次完整新飞行。
共 26 项相关 Python 测试通过，其中新增 13 项；Ruff、C# 501 帧/6 组坐标轴检查和
实际 Editor 导入通过。没有因为只读审计缺陷再飞一次或放宽飞行标准。

修正版只读复审入口：

```powershell
.venv\Scripts\python.exe -m tools.accept_live_mission_viewer --audit-only <原始证据目录> --archived-sources
```

复审以独占方式生成新的 `revised-audit-v2.json`，不会覆盖原文件。规则见
`configs/autonomy/live_mission_viewer_audit_v2.json`。可跨机器阅读的指标与本机证据位置
见 `results/autonomy/live_mission_viewer_summary.json`；原始记录和修正版审计源码 ZIP
均在 `C:\Users\15077\.codex\artifacts\quadcontrol-live-autonomy-viewer`。
