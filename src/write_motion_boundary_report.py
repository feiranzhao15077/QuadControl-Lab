"""Render sampled duration outcomes and keep hardware/optimality claims bounded."""
from pathlib import Path
from analyze_passive import read_json

ROOT=Path(__file__).resolve().parents[1]
rows=read_json(ROOT/"runs/motion_boundary_analysis_v1/summary.json")
intervals=read_json(ROOT/"runs/motion_boundary_analysis_v1/sampled_intervals.json")
steps=read_json(ROOT/"runs/motion_boundary_analysis_v1/step_diagnostics.json")
steptext="| 机体 | 1 ms触地 | 0.5 ms触地 | 最大位置差 m | 最大姿态差 ° | 旧轨迹诊断阈值 |\n|---|---|---|---:|---:|---|\n"+"\n".join(
    f'| {r["vehicle"]} | {"是" if next(x for x in rows if x["id"]==r["id"].removesuffix("_dt_half"))["abort_reason"]=="ground_plane_reached" else "否"} | {"是" if r["abort_reason"]=="ground_plane_reached" else "否"} | {r["trajectory_comparison"]["max_position_difference_m"]:.3f} | {r["trajectory_comparison"]["max_attitude_difference_deg"]:.3f} | {"通过" if r["trajectory_comparison"]["within_previous_diagnostic_limits"] else "未通过"} |' for r in steps)
table=[]
for kind in ["pitch_reversal","roll360"]:
    for level in ["medium","hard"]:
        rr=[r for r in rows if r["kind"]==kind and r["level"]==level]
        statuses=["通过" if next(r for r in rr if r["vehicle"]==v)["passed"] else "失败" for v in "ABC"]
        table.append(f'| {"俯仰反转制动" if kind=="pitch_reversal" else "360°滚转"} | {rr[0]["seconds"]:.2f} | '+" | ".join(statuses)+" |")
details="\n".join(f'| {r["id"]} | {r["tracking_deg"]:.3f} | {r["rate_error_radps"]:.3f} | {"—" if r["brake_rate_radps"] is None else format(r["brake_rate_radps"],".3f")} | {r["tail_peak_N"]:.5f} | {"、".join(r["failed_checks"]) or "无"} |' for r in rows)
splits="\n".join(f'- {r["kind"]} / {r["vehicle"]}：最短已通过样本 {r["shortest_tested_pass_s"]:.2f} s；最长已失败样本 {r["longest_tested_fail_s"]} s。' for r in intervals)
report=f'''# 动作时间缩短后的失败样本与能力区间

_2026-11-11 · 固定后20 cm、180°尾桨；300 W共同推进输入预算；Python仿真_

## 关键结论与暂停节点

已测到当前闭环方法的失败样本，但**硬档滚转的恢复结局尚未数值收敛**。C在1 ms下未触地，却违反恢复速度标准；0.5 ms下触地。不能把1 ms的未触地现象当成尾桨收益。A/B/C在0.30 s滚转下两种步长都没有完整通过，但“动作失败分类相同”不能掩盖恢复/触地结局改变。

按用户“复杂问题提醒切Astra”的要求，本轮停止增加模型或控制修改，交付失败与数值差异，建议Astra审查后再决定下一步。没有为了得到有利结果改变阈值、覆盖原始记录或继续密集扫点。

## 本轮目标与条件

沿用上一批新动作，完成12项更短时长的正向A/B/C对照。A为原四旋翼，B为加装机构但尾桨关闭，C为允许尾桨工作。俯仰与滚转分两个独立批次执行，同一动作内条件一致。没有改变动力学、反馈增益、分配器或通过标准。

俯仰仍为0→+60°→−60°→0，两次120 ms停留。新三段旋转为150/220/150 ms（总0.76 s）和100/140/100 ms（总0.58 s）。前次0.94 s已通过。滚转仍连续+360°，新时长0.45/0.30 s，前次0.65 s已通过。

沿用动作期间100 Hz采样的姿态误差≤10°、角速度参考误差≤1.5 rad/s、停留前40 ms后角速度≤1 rad/s、轴向总行程误差≤20°，以及原高度/恢复要求。故“失败”可能是跟踪要求不满足，并不自动等于触地。条件均为研究假设。

## 结果

| 动作 | 总动作时间 s | 原机A | 尾桨关闭B | 允许工作C |
|---|---:|---|---|---|
{chr(10).join(table)}

| 工况 | 最大姿态误差 ° | 最大角速度误差 rad/s | 制动后段角速度 rad/s | 尾桨峰值 N | 未满足判据 |
|---|---:|---:|---:|---:|---|
{details}

## 已测通过/失败样本

{splits}

这些仅是有限采样点之间的性能分界，**不证明性能随时长严格单调，也不是理论最短时间或硬件极限**。当前反馈控制、分配、功率、执行器响应和给定参考共同决定了结果。

俯仰的分段时长为对齐控制时刻作了离散取值，并非所有旋转段严格按同一个比例缩放；所列通过/失败间隔针对这些具体分段组合。滚转则保持相同360°平滑曲线，只改变总时长。本轮只测正向，未把结果推广到反向。

报告未将加装组的失败全部归因于某一个因素。summary.csv记录动作期间控制器输出限幅/力矩限幅周期、预测分配力矩残差、候选求解拒绝和回退，便于区分控制限幅与实际执行器不足。旋翼惯量、效率及尾桨低推力外推仍未标定。

![前次与本次已保存样本的角速度跟踪误差，横轴为预设动作时长；连线仅连接离散样本。](../figures/motion_boundary.png)

图采用真实Python数据，保留失败点。角速度误差只是一项通过条件，完整结论以表中全部判据为准；不通过插值推定中间时长是否成功。

## 验证与保存

实际轨迹独立核对时钟、功率/能量、主尾气动力矩、旋翼角动量、预测转速及抽样原RK4重放。验证在`runs/motion_boundary_analysis_v1/validation.json`；无新物理实现，因此没有重复整套单元测试。

额外步长检查保存在独立配置和批次中，按观察到的恢复差异选择，原失败与条件保留。没有把重跑结果覆盖进原表。

本轮在看到B硬档滚转触地而A仍恢复后，另行声明同档A/C的0.5ms两项检查，使用相同控制周期、目标和阈值：

{steptext}

动作通过分类、是否触地与完整轨迹数值接近度分别解释；即使分类相同，超过旧诊断差异阈值也不能称为轨迹收敛。

A、B、C三个强滚转样本的轨迹差异均超过既定数值诊断阈值，C的触地分类改变最明显。因此硬档恢复细节只能当作这些离散步长下的观测，不能提升为可信的构型优势。提前触地工况的较小累计电能不能解释为节能。

看到C未触地而B触地后，再单独声明B的0.5ms诊断，总计3项数值复核。B在两种步长均触地，C的触地分类改变，因此本轮没有证明辅助恢复收益。所有首批12项和追加3项都保存。

![硬档滚转的实际高度轨迹：C在两种步长下恢复/触地结局不同，触地数据在终止处停止。](../figures/motion_boundary_step.png)

本轮只核对了模型账本与抽样物理步，并未证明离散电机响应、分配局部解及失败恢复轨迹已收敛。可能需审查的来源包括：Euler电机步进与刚体RK4的分步耦合、强饱和下局部求解/初值敏感性、预测力矩残差积分门、状态误差在恢复阶段放大。它们是候选解释，尚未完成因果分离。

- 事先方案：`configs/motion_boundary_plan.json`。
- 输入：`configs/motion_boundary_pitch_reversal.json`、`motion_boundary_roll360.json`。
- 原始数据：`runs/motion_boundary_pitch_reversal_v1`、`motion_boundary_roll360_v1`。
- 步长诊断：`runs/motion_boundary_roll_step_v1`、`motion_boundary_roll_B_step_v1`及对应配置。
- 汇总、诊断、源码及输入哈希：`runs/motion_boundary_analysis_v1`。
- 前次通过样本：`runs/motion_suite_v1`，未重新运行。

每例包含原始条件、实际状态与主尾旋翼/功率、求解器记录、结果和源码ZIP。原自主穿林仓库与旧仓库未修改；全部为计算研究，未进行实物验证。

## 下一步决策依据

若C并未获得A不能通过的新样本，应先检查为何尾桨未被充分使用，以及在同等精度/功率下的控制目标与分配选择，再开展细密时间搜索。失败样本已经足以提示当前方法的限制，不必靠不断重复同类测试寻找正结果。涉及关键控制架构或多轴耦合时，按用户要求先提示切换Astra。

交给Astra的具体问题：先决定用怎样的收敛/局部解诊断区分数值问题和真实恢复差异；再决定是否采用覆盖尾电机响应的未来参考预测，让尾桨提前参与制动。当前90 ms恒定请求敏感性模型不能替代这项控制设计。保持原四旋翼的同等优化机会，暂不确定新机构尺寸或推进三维结构。
'''
(ROOT/"docs/motion_boundary_report.md").write_text(report,encoding="utf-8")
