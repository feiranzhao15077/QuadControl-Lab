# 仿真计算性能：净空筛选与场景校验缓存

本轮改善计算吞吐，飞机参考速度、1 ms 物理步长、RK4、传感器、控制器和验收门槛
保持原值。优化没有进入旧恢复协议固定摘要的 `navigation/world.py`。

## 定位瓶颈

原始 `forest_l2_medium` 任务在巡航 [40,41] s 的 headless cProfile 记录显示：
统计窗口总计约 3.938 s，连续净空审计约 0.986 s，其中线段/盒体精算 68,000 次、
约 0.908 s。每个物理区间都遍历全部 68 个盒体。另有每毫秒重复解析相同场景 JSON
的开销。这里的调用统计含 Profiler 开销，不能直接等同于正常仿真墙钟。

参考 [Python cProfile 文档](https://docs.python.org/3.11/library/profile.html)定位调用
耗时；碰撞/距离加速参考 [Coal/FCL 的距离下界和广相思想](https://github.com/coal-library/coal)，
没有引入该库或替换原来的精确距离算法。

## 可选净空筛选

`navigation/screened_clearance.py` 为线段包围盒与每个障碍盒计算 L∞ 距离下界。
按下界排列候选；已经证明比当前精算最小值更远的盒体无需再次精算。留下的候选
仍调用原有 `segment_box_distance`。64 ULP 坐标舍入保护保留近似并列候选；超出
有限、适中坐标范围时回到完整旧求解。空地图、贯穿、相切、角点、零长线段和
替换几何均有测试。

新 `ScreenedContinuousAudit` 沿用原有 RK4 弦偏差与净空运算、原门槛和失败策略。
为保持历史源码字节，正常区间的审计组合独立实现并与旧实现对照；一旦进入制动，
整个区间直接交给旧 `ContinuousAudit.committed`。新执行模式需显式启用，旧入口
默认仍使用旧净空实现。

## 有界场景校验缓存

`PoseSample` 只缓存成功校验过的完整不可变 JSON 与摘要组合，最多四份小文档。
超过缓存长度上限的文档仍正常逐次校验，不在缓存中保留。改变 JSON 内容或摘要
会重新执行 SHA-256 和 schema 检查；失败不缓存。机体数值、来源、阶段与参考仍在
每个样本上单独校验。缓存不参与估计器、控制器或地图更新。

## 组件对照

从此前完整飞行逐个读取真实 1 ms 姿态区间，固定 stride=53，得到 4,827 对线段，
覆盖整次起降。四轮按旧/新、新/旧交替测量，所有最小距离结果字节相同。
中位组件加速约 **10.36 倍**，超过预先声明的 2 倍组件目标。
这是距离查询组件的测量，不代表整个飞行仿真提升十倍。

同一 [40,41] s 统计窗口的调用对照：

| 指标 | 原路径 | 优化路径 |
| --- | ---: | ---: |
| cProfile 统计总时间 | 3.938 s | 2.857 s |
| 连续净空审计累计时间 | 0.986 s | 0.152 s |
| 障碍盒精算次数 | 68,000 | 4,820 |
| JSON 解码次数（全部调用者） | 1,012 | 18 |

各行累计时间有包含关系，不能相加。优化窗口的场景 schema 校验只发生 6 次；
其余 JSON 解码来自其他调用者。两次 41 s 前缀的完整状态摘要相同，六份原始物理、
轨迹、控制、估计、净空、场景文件都与已有完整记录的对应字节前缀相同。
前缀墙钟约从 103.717 s 降到 75.448 s，但这里包含启动及局部统计开销，且每档
只测了一次，不能替代完整任务或稳定吞吐测量。

## 使用与复现

```powershell
.\tools\run_live_mission_viewer.ps1 -ScreenedClearance
```

默认端口及 Connect Python → Play 操作与[实时入口](live_mission_viewer_delivery.md)相同。
不带该开关保留旧净空执行模式。完整执行协议为
`configs/autonomy/flight_performance_v1.json`。

调用统计工具：

```powershell
.venv\Scripts\python.exe -m tools.profile_live_mission --output-root <新的根目录>
.venv\Scripts\python.exe -m tools.profile_live_mission --screened-clearance --output-root <新的根目录>
```

工具在 40 s 开启统计、41 s 按声明中断数值实验；记录 INTERRUPTED，不记作成功
完成任务。每次调用产生独立目录、原始源码快照、物理前缀和 `profile.pstats`。

## 完整任务结果

本轮仅运行一次完整优化任务，实际 Unity 与外围审计均直接 PASS，没有完整飞行
重试或事后放宽审计。仍在 255.851 s 完成起降及停机，共 255,851 个物理提交。
完整 `samples.csv`、`trajectory.csv`、`controls.jsonl`、`estimation.jsonl`、
`clearance.csv`、`scenes.jsonl` 六份文件与旧中噪声 L2 基线逐字节相同；包含每个
1 ms 区间的保守净空与 RK4 曲线偏差，没有用较松净空界替代原结果。

本机整段墙钟从上一轮同任务约 **1068.985 s 降到 727.156 s**，耗时减少约
**32.0%**，观察到的吞吐提升约 **1.47 倍**。仿真/墙钟比约从 0.239 提升到 0.352，
仍慢于实时。这里是一次当前飞行与历史同机同任务的对比，桌面负载未完全受控；
不能作为普遍速度保证。组件四轮交替对照与整段单次观察应分开解读。

场景校验缓存命中 254,821 次、未命中 1,202 次，命中率约 99.53%，末态仅保留
4/4 项。机体校验没有因缓存减少。实际显示 12,825 个状态、1,189 个地图修订，
最大位置绘制误差约 2.6384e-7 m，姿态绘制误差约 9.3571e-10 rad。暂停、重置、
新任务身份、全部任务阶段均通过实际按钮/Player 帧检查。结束后会话线程停止、
Editor 退出码 0、编排无异常；原完整运行源码快照在审计时逐一匹配。

53 项唯一相关 Python 用例通过：初轮 52 项，后续仅针对构造器小修正验证了
12 项几何用例（新增一项，其余不重复计数）。全部相关源码通过 Ruff。
历史 `navigation/world.py` 及旧恢复协议保持原字节。

完整验收后修正了索引构造器对一次性迭代器的支持：两个边界数组都从已保存的
不可变 tuple 构建。实际飞行本就使用 tuple，构造数据相同；每步 `minimum` 和
`committed` 方法 AST 未变。该修正有独立单测与前后源码摘要记录，没有再次飞行。
实际完整验收所执行的源码仍以原始 `source.zip` 为准。

可读汇总：`results/autonomy/flight_performance_summary.json`。
本机原始记录、统计文件、完整验收与构造器修正记录均保留在
`C:\Users\15077\.codex\artifacts\quadcontrol-flight-performance`。

完整实际 Editor 验收入口：

```powershell
.venv\Scripts\python.exe -m tools.accept_live_mission_viewer --screened-clearance --output-root <新的根目录>
```

若继承 Conda 证书环境，可参考上一轮交付的进程级处理；本轮同样保持 TLS 验证
启用，没有更改系统信任或账户。此结果不推广为新场景、风扰动、真实传感器或
制动恢复验收；后续任务设置与准入工作继续按独立协议推进。
