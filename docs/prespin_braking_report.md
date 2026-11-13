# 准备—预转—刹停—姿态保持：仿真结果

2026-11-13。A通过40,30ms窗口；B通过40,30ms窗口；C通过40,30ms窗口。部分尾关闭诊断未通过，说明对应固定主桨序列依赖尾输入；这仍不能证明C优于经过充分优化的B。

本轮是固定180°尾向参数下的短时三维离线控制片段，不是完整高难度动作、实时MPC或实物试验。模型和参数身份见[prespin_braking_model.md](prespin_braking_model.md)。

## 条件与结论边界

准备0.3s、制动40/30/20ms、姿态保持0.2s。初始俯仰−0.6rad、角速度2rad/s；尾桨从零开始。A原机，B装机尾关闭，C装机尾允许工作。每组每窗口两初值、180迭代/60CPU秒上限，共18次优化；其中0次求解器返回成功、8项最终候选通过独立原物理和预测一致性检查。两类“成功”不混用。

所选结果使用预声明目标最低的有效候选，C还包含核验过的B零尾驱动回退。下表模型电能计入全部准备时间，采用1ms原Python输出。相对电能差为正表示多耗电。不同窗口的总任务时长也不同，不用跨窗口电能下降宣称效率提升。

| 窗口 ms | A 电能 J | B 电能 J | C 电能 J | C相对B | C相对A | A/B/C双步长通过 |
|---|---:|---:|---:|---:|---:|---|
| 40 | 46.572 | 51.361 | 48.365 | -5.83% | +3.85% | 通过/通过/通过 |
| 30 | 46.799 | 62.112 | 49.141 | -20.88% | +5.01% | 通过/通过/通过 |
| 20 | — | — | — | — | — | 未通过/未通过/未通过 |

以下保留阶段能量及实际尾推力，便于分辨尾电机是否真的预转：

| 组/窗口 | 候选来源 | 准备/制动/保持 J | 刹停入口尾推力 N | 峰值尾推力 N | 步长位置差 m |
|---|---|---|---:|---:|---:|
| A/40 | prespin_braking_A40s1_v1 | 36.356/2.892/7.323 | 0 | 0 | 2.39e-06 |
| B/40 | prespin_braking_B40s1_v1 | 40.462/3.338/7.561 | 0 | 0 | 2.53e-06 |
| C/40 | prespin_braking_C40s0_v1 | 40.217/2.742/5.406 | 4.77564e-05 | 6.76228e-05 | 2.8e-06 |
| A/30 | prespin_braking_A30s1_v1 | 36.319/2.891/7.589 | 0 | 0 | 2.68e-06 |
| B/30 | prespin_braking_B30s1_v1 | 40.939/3.495/17.678 | 0 | 0 | 2.44e-06 |
| C/30 | prespin_braking_C30s1_v1 | 40.517/3.351/5.273 | 0.019919 | 0.0200607 | 3.17e-06 |

有限时域优化允许下降和降低末态转子储能，终态不是同一悬停平衡。故电能差只适用于这一任务，不能直接当作可重复飞行循环节能收益。所有初/末转子动能、入口机体与转速状态、高度、速度和功率均在原重放summary中。

## 尾输入归因诊断

40ms的C候选能耗低于有限求解预算内找到的B候选，但尾推力几乎为零。观察到这一混淆后，在诊断运行前保存`prespin_tail_ablation_plan.json`，限定最多三项0.5ms重放：主桨指令逐点不变，只将尾驱动置零，装机质量/重心/惯量与任务门槛不变。不额外优化、不修改原18次候选的选取或表格。该补充在原批次之后明确标记，避免将改善主桨指令误记为尾桨收益。

| 窗口 ms | 原C半步任务 | 相同主桨指令、尾关闭 | 关闭尾后减少电能 J | 最大姿态差 ° |
|---|---|---|---:|---:|
| 40 | True | True | 0.000197159 | 0.0619763 |
| 30 | True | False | 0.0659271 | 2.68206 |

若关尾仍通过，得到的是同样合格的零尾可行序列，原先C/B的能量差不能当作额外执行器的必要贡献。相反，若关尾失败，也只说明这条固定主桨序列需要尾输入，不能宣称其他零尾序列不存在。全部诊断输出在`runs/prespin_tail_ablation_v1`。

## 数值验证与失败保留

前置解析匀速俯仰解与原Python三组位置/速度误差小于1e−12量级，CasADi与原模型控制节点一致；B/C零尾转移和能量完全一致。该前置恒定驱动工况故意不刹停，完整新任务判定失败，不能统计成动作成功。

开发批次`prespin_braking_preflight_v1`在A轨迹保存之后遇到NumPy布尔值JSON序列化错误，物理原始输出和错误栈保留。只修正类型转换，v2通过后才开展优化，没有修改物理方程和验收容差。

每个最终候选都从相同声明初态用原Python重放，所有失败在下表和`runs/prespin_braking_report_v1/all_candidates.csv`，未删掉较差初值。每组选中候选仅追加一次0.5ms重放；双步长通过仍只表示所测输入的数值与任务门槛通过，不是反馈鲁棒保证。

| 组/窗口/初值 | 求解状态 | 原任务 | 预测一致 | 有效候选 | 电能 J |
|---|---|---|---|---|---:|
| A/40/0 | Maximum_Iterations_Exceeded | True | True | True | 47.245 |
| A/40/1 | Maximum_Iterations_Exceeded | True | True | True | 46.572 |
| B/40/0 | Maximum_Iterations_Exceeded | False | True | False | 51.502 |
| B/40/1 | Maximum_Iterations_Exceeded | True | True | True | 51.361 |
| C/40/0 | Maximum_CpuTime_Exceeded | True | True | True | 48.365 |
| C/40/1 | Maximum_CpuTime_Exceeded | False | False | False | 53.887 |
| A/30/0 | Maximum_Iterations_Exceeded | True | True | True | 49.092 |
| A/30/1 | Maximum_Iterations_Exceeded | True | True | True | 46.799 |
| B/30/0 | Maximum_CpuTime_Exceeded | False | False | False | 9.512 |
| B/30/1 | Maximum_Iterations_Exceeded | True | True | True | 62.112 |
| C/30/0 | Maximum_CpuTime_Exceeded | False | False | False | 52.480 |
| C/30/1 | Maximum_CpuTime_Exceeded | True | True | True | 49.141 |
| A/20/0 | Restoration_Failed | False | False | False | 23.346 |
| A/20/1 | Restoration_Failed | False | False | False | 60.008 |
| B/20/0 | Restoration_Failed | False | False | False | 48.264 |
| B/20/1 | Restoration_Failed | False | False | False | 70.319 |
| C/20/0 | Maximum_Iterations_Exceeded | False | False | False | 86.759 |
| C/20/1 | Maximum_Iterations_Exceeded | False | False | False | 79.368 |

## 数据与复现

![实际Python仿真数据：所有求解候选电能、所选短窗口的角速度/高度、所选C尾推力](../figures/prespin_braking.png)

图中淡色圆点为有效最终候选，叉号为无效最终候选；方块连线是所选有效结果，C可采用B零尾回退。角速度、尾推力和高度均直接读取原物理逐步输出。没有示意动画或实物数据。

计划`configs/prespin_braking_plan.json`；运行调度`src/prespin_braking_batch.py`；单次入口`src/prespin_braking_run.py`。每次保存源码/条件快照、哈希、求解迭代和状态、指令、原物理轨迹及功率/动量账本。批次总索引`runs/prespin_braking_batch_v1/result.json`。图表脚本`src/analyze_prespin_braking.py`只读取已有数据，不重新仿真；输出目录只新建，复现时须选择新报告目录。

本轮不增加其他动作、不调整硬件或门槛、不追加初值/时间窗口。非凸局部求解不证明全局最优；没有找到收益时也不能据此否定所有可转向、伸缩或其他动作方案。
