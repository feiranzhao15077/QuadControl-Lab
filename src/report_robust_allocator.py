"""Publish saved allocator ablations and closed-loop results, without reruns."""
import hashlib
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

ROOT=Path(__file__).resolve().parents[1]
OUT=ROOT/"runs/allocator_robustness_report_v1"


def read(p):return json.loads(p.read_text(encoding="utf-8"))


def write(p,x):p.write_text(json.dumps(x,ensure_ascii=False,indent=2,allow_nan=False),encoding="utf-8")


def main():
    initial=ROOT/"runs/allocator_robustness_analysis_v1"
    quarter=ROOT/"runs/allocator_robustness_quarter_analysis_v1"
    rows=read(initial/"summary.json")
    pairs=read(initial/"step_comparisons.json")
    validation=[read(initial/"validation.json")]
    if read(initial/"conditional_followup.json")["required"]:
        rows+=read(quarter/"summary.json");pairs+=read(quarter/"step_comparisons.json")
        validation.append(read(quarter/"validation.json"))
    offline=read(ROOT/"runs/allocator_robustness_offline_v1/validation.json")
    old=read(ROOT/"runs/motion_boundary_analysis_v1/summary.json")
    OUT.mkdir(exist_ok=False)
    write(OUT/"all_flights.json",rows);write(OUT/"all_step_pairs.json",pairs)
    frozen=read(ROOT/"runs/allocator_robustness_offline_v1/summary.json")
    worse=[r for r in frozen if r["variant"]=="combined" and r["objective"]>r["old_objective"]+1e-5]
    metrics=dict(total_flights=len(rows),complete_maneuver_passes=sum(r["passed"] for r in rows),
        ground_events=sum(r["ground"] for r in rows),
        physics_audits_passed=all(r["all_passed"] for r in validation),
        failed_solver_trials=sum(r["failed_solver_trials"] for r in rows),
        selected_nonconverged_candidates=sum(r["selected_nonconverged_candidate"] for r in rows),
        combined_micro_driver_spread_radps=offline["ablations"][-1]["micro_max_driver_spread_radps"],
        worse_old_objective_count=len(worse),
        worst_old_objective_relative_increase=max(((r["objective"]-r["old_objective"])/max(1,r["old_objective"]) for r in worse),default=0),
        half_quarter_all_within_limits=all(r["within_old_diagnostic_limits"] for r in pairs if "quarter" in r["right"]))
    write(OUT/"derived_metrics.json",metrics)
    files=[p for d in [initial,quarter,ROOT/"runs/allocator_robustness_offline_v1"] if d.exists() for p in d.glob("*.json")]
    with plt.rc_context({"font.size":10,"axes.spines.top":False,"axes.spines.right":False}):
        fig,axs=plt.subplots(1,2,figsize=(12,4.7),layout="constrained")
        for folder,label,color,ls in [
            ("motion_boundary_roll360_v1/roll360_hard_C","Old / 1 ms","#888888",":"),
            ("motion_boundary_roll_step_v1/roll360_hard_C_dt_half","Old / 0.5 ms","#D55E00","--"),
            ("allocator_robustness_hard_v1/robust_hard_C","Revised / 1 ms","#0072B2","-"),
            ("allocator_robustness_half_v1/robust_hard_C_dt_half","Revised / 0.5 ms","#009E73","-.")]:
            p=ROOT/"runs"/folder/"physics.npz";a=np.load(p)["samples"];files.append(p)
            axs[0].plot(a[:,0],a[:,3],label=label,color=color,ls=ls)
        axs[0].axhline(0,color="#555555",lw=.8)
        axs[0].set(title="A. C: altitude, hard 0.30 s roll",xlabel="Simulation time (s)",ylabel="Altitude (m)")
        axs[0].legend(fontsize=9)
        for v,c,m in [("A","#555555","o"),("B","#D55E00","s"),("C","#0072B2","^")]:
            pr=[p for p in pairs if p["vehicle"]==v]
            axs[1].plot(range(len(pr)),[p["attitude_deg"] for p in pr],color=c,marker=m,label=v)
        axs[1].axhline(.4,color="#777777",ls="--",label="Prior diagnostic limit")
        axs[1].set_xticks([0,1],["1 vs 0.5 ms","0.5 vs 0.25 ms"])
        axs[1].set(title="B. Revised allocator: trajectory differences",ylabel="Maximum attitude difference (deg)",ylim=(0,None))
        axs[1].legend(fontsize=9)
        for ax in axs:ax.grid(axis="y",alpha=.2)
        fig.suptitle("Allocator numerical repair / actual Python simulation data\nNo ground event is not a maneuver pass; finite-step convergence assessed separately",fontsize=12)
        fig.savefig(ROOT/"figures/allocator_robustness.png",dpi=170)
        fig.savefig(ROOT/"figures/allocator_robustness.pdf")
        plt.close(fig)
    offline_table="\n".join(f"| {r['variant']} | {r['solver_failed_trials']} | {r['micro_max_driver_spread_radps']:.3g} | {'是' if r['strict_feasible'] else '仅满足旧容差'} |" for r in offline["ablations"])
    hard=[r for r in rows if r["level"]=="hard"]
    hard_table="\n".join(f"| {r['vehicle']} | {r['physics_dt_s']*1000:g} | {r['tracking_deg']:.3f} | {r['rate_error_radps']:.3f} | {r['final_speed_mps']:.4f} | {'是' if r['ground'] else '否'} | {'通过' if r['passed'] else '失败'} |" for r in hard)
    pair_table="\n".join(f"| {r['vehicle']} | {'0.5 / 0.25' if 'quarter' in r['right'] else '1 / 0.5'} | {r['position_m']:.5f} | {r['attitude_deg']:.4f} | {r['body_rate_radps']:.4f} | {'通过' if r['within_old_diagnostic_limits'] else '未通过'} |" for r in pairs)
    energy_table="\n".join(f"| {r['vehicle']} | {r['energy_J']:.2f} | {r['tail_peak_N']:.4f} | {r['tail_impulse_Ns']:.5f} |" for r in rows if r["batch"]=="hard")
    trial_table="\n".join(f"| {r['id']} | {r['failed_solver_trials']} | {r['selected_nonconverged_candidate']} | {r['selected_seed_retained']} |" for r in rows)
    next_step="尚未达到旧数值诊断标准，下一步应集中审查电机/刚体耦合积分的精度；不继续加密动作时长或根据微小B/C差异优化位置。" if not metrics["half_quarter_all_within_limits"] else "半步与四分之一步比较已满足旧诊断限，可在保留三步长证据的条件下，再将同一数值策略用于俯仰反转制动。"
    report=f"""# 分配器数值修正与闭环复核

_2026-11-11 · 独立研究分支 · 实际Python仿真，无实物验证_

修正已通过已存分岔输入与必要单元验证。之前仅1e-10rad/s求解初值变化就引发约97.72rad/s输出差，在同组冻结输入下，组合修正后的最大指令差约{metrics['combined_micro_driver_spread_radps']:.3g}rad/s。**这说明已复现的微小初值分岔受到控制，不代表已证明所有状态的数值稳定性。**

完成{len(rows)}次完整闭环运行：较慢0.45s滚转三组仍通过；更快0.30s滚转在已测步长下仍失败。此次全部未触地，但B/C的末段恢复速度仍超过标准。步长比较见下表，不能用“不触地”代替动作成功或数值收敛。

## 本轮修改范围

原 `dynamic_allocation.py` 保持原样，新增 `robust_allocation.py`，源工作树提交 `e2e1b5f`。复用同一物理模型、10ms恒定当前目标预测、100Hz控制、反馈增益、积分门与同一组A/B/C参数；没有引入未来轨迹MPC、尾桨转向/伸缩或更高阶物理积分。

1. 求解器接收原加权目标及梯度除以正标量 `max(1, sum((target/scales)^2))`。它在一次求解内恒定，数学上的最小点与各轴相对权重不变；有限精度下停止行为会变，因此明确使用缩放后ftol=1e-11，maxiter仍60。
2. 初值和最终候选必要时裁剪转速边界，并沿指令射线缩小到经核对的可行点。48次二分保持可行下端点；不是最近点投影或全局最优声明。零驱动锚点若无法核实可行，显式报错，不默许违规指令。
3. 将可行初值、可行迭代点和核验后的最终候选按**原目标函数**比较；最终输出不会劣于本轮经核验的初值。求解器失败后也可以保留已有可行进展，并独立记录未收敛状态。

每个预测物理步仍满足原300W功率上限及1e-5W余量、20N主旋翼命令上限和转速界限。新最终核验采用归一化约束最小值≥0，没有放宽原来约束；物理功率限制器继续保留。状态8/9仍如实记录，没有改写成成功。

`accepted`在新实验中表示“使用了经核验的求解进展”；`solver_success`仍是原求解状态，`selection_status`区分收敛候选、未收敛可行候选和保留初值。报告没有把旧字段的失败次数直接与新字段混算。该字段定义写入每条分配记录。

## 冻结输入与拆分对照

事先计划 `configs/allocator_robustness_plan.json`。使用上轮全部35个冻结输入，对三个策略各运行一次，共105次分配调用；输入包含相同状态/目标下的初值与预测步长组合、重复和微扰，不是独立随机样本或成功概率。

| 策略 | 未收敛求解次数（每策略70个初值求解） | 微扰最大指令差 rad/s | 全部输出严格可行 |
|---|---:|---:|---|
{offline_table}

组合策略35个输出都满足严格约束且不劣于其可行初值，微扰差低于事先0.1rad/s诊断门槛，因而启动闭环。仅缩放策略保留旧的−1e-8归一化可行性容差，所以表中“仅满足旧容差”不是超出300W物理限制的证明。仅候选保留策略仍有较多求解失败，说明终止状态与候选可用性应分开看。

组合策略与旧输出比较，有{metrics['worse_old_objective_count']}个目标值高出1e-5以上，最大相对增加约{metrics['worst_old_objective_relative_increase']:.3g}；保留这些不利差异，不声称每次都优于旧解，也不作全局最优宣称。新策略严格核验与数值停止方式不同，不能仅据微小目标值差推断机体能力。

9项针对性测试通过，包含原预测雅可比、实际电机/角动量匹配，以及新增的“求解失败仍保留更优可行迭代点”“不可行终点修复”“拒绝非有限输入和不可行锚点”。没有重复与本改动无关的全套测试。

## 闭环结果

首批9项为0.45s的A/B/C在1ms运行，以及0.30s的A/B/C在1ms和0.5ms运行。三组强工况的首对步长差均超旧诊断限，依预声明规则追加0.25ms三项，未继续调参。初始高度、预爬升、12s恢复、功率和阈值沿用旧协议。

0.45s三组通过，最大姿态误差约3.934–3.935°，角速度跟踪误差约0.701rad/s，与旧结果接近。以下为强工况，原要求动作姿态误差≤10°、角速度参考误差≤1.5rad/s，末段速度≤0.25m/s，另有位置/高度/姿态/角速度恢复等判据。

| 组别 | 物理步长 ms | 动作最大姿态误差 ° | 动作最大角速度误差 rad/s | 末段最大速度 m/s | 触地 | 完整动作 |
|---|---:|---:|---:|---:|---|---|
{hard_table}

原B在1ms和0.5ms触地、原C在0.5ms触地；新策略在本批已测步长均未触地，说明数值分配策略可以明显影响这类强工况结局。但新B/C仍有恢复速度失败，三组均未完成符合要求的0.30s滚转，不能称为飞行能力验证通过。A/B/C皆接受同一数值修正，未单独优待尾桨工作组。

| 组别（新1ms强工况） | 完整任务模型电能 J | 尾桨峰值 N | 尾桨冲量 Ns |
|---|---:|---:|---:|
{energy_table}

原B提前终止的累计电能不与新完整任务直接比较节能。能量是现有简化电气模型的积分，未包含未知实物电池/电调损耗，不能当作实测续航。

## 数值收敛与剩余限制

同一初始条件与控制周期，在所有共同物理时间点比较，禁止终止后的外推。旧诊断限：位置0.04m、姿态0.4°、体轴角速度0.15rad/s；动作通过分类和是否触地另行记录。

| 组别 | 相邻步长 ms | 最大位置差 m | 最大姿态差 ° | 最大角速度差 rad/s | 旧诊断限 |
|---|---:|---:|---:|---:|---|
{pair_table}

{next_step}

当前仍保留电机Euler步进、末值气动力保持和刚体RK4的分步组合。上轮固定指令实验显示步长减半时局部误差约减半；这支持继续检查分步积分，但本轮没有独立剥离所有非线性反馈、积分门和局部求解误差，所以不宣称剩余差异全由Euler导致。

所有新运行的时钟、力矩、角动量、功率/能量、实际转速预测与抽样RK4重放核验通过；新输出严格可行且不劣于可行初值。这些账本一致性检查不等于完整轨迹收敛。闭环仍有{metrics['failed_solver_trials']}次初值求解未收敛，其中{metrics['selected_nonconverged_candidates']}个控制周期使用了经核验的未收敛候选，失败详情全部保存：

| 运行 | 未收敛初值求解次数 | 使用未收敛可行候选周期 | 保留初值周期 |
|---|---:|---:|---:|
{trial_table}

![保存数据绘制：旧/新C组强滚转高度，以及新策略在相邻步长间的最大姿态差。旧触地轨迹在终止处停止；未触地并不代表通过动作要求。](../figures/allocator_robustness.png)

图只连接保存的确定性样本，不含示意动画、插值补造的触地后轨迹或实物数据；步长差曲线不是统计置信区间。

## 对尾部单旋翼构想的含义与下一步

本轮解决的是一项妨碍判断的数值问题，尚未证明尾桨扩大动作能力。当前固定180°、位于纵向中面的尾桨，其直接推力矩由 `r×F` 给出：`r_y=F_x=F_y=0`，故直接滚转力矩为零；它仍可能通过俯仰/偏航补偿、旋翼角动量与主桨分配间接影响滚转。不能由这一项滚转试验就否定其在俯仰制动中的作用。

下一步应先满足必要的数值可信度，再将同一修正用于已经定义的俯仰反转制动，比较主桨饱和、辅助推力使用与恢复要求；之后再决定是否改变任务推力目标或引入未来参考。保留原尾部单旋翼构想，当前没有确定新机构尺寸或推进完整三维结构。

## 文件与复现

- 方案：`configs/allocator_robustness_plan.json`；各闭环配置为`allocator_robustness_medium/hard/half/quarter.json`。
- 冻结输入与测试：`runs/allocator_robustness_offline_v1`，全部105次调用和原始候选/终止状态。
- 闭环：`runs/allocator_robustness_medium_v1`、`hard_v1`、`half_v1`、`quarter_v1`（各带完整前缀）；每例含条件、状态、电机/功率、分配候选与源码快照。
- 独立审计：`runs/allocator_robustness_analysis_v1`及`allocator_robustness_quarter_analysis_v1`；展示与派生指标：`runs/allocator_robustness_report_v1`。
- 源码：独立工作树`experiments/tail_auxiliary/robust_allocation.py`，补丁`sources/robust_allocation_code_changes.patch`；本轮未修改自主穿林工作树或旧仓库。
- 运行顺序：`validate_robust_allocator.py` → `prepare_robust_closed_loop.py` → 使用新实验入口运行声明批次 → `analyze_robust_closed_loop.py`（初批、条件追加）→ `report_robust_allocator.py`。所有输出目录拒绝覆盖旧批次。

数值接口参考SciPy的[优化器回调和结果说明](https://docs.scipy.org/doc/scipy/reference/generated/scipy.optimize.minimize.html)及[SLSQP终止准则](https://docs.scipy.org/doc/scipy/reference/optimize.minimize-slsqp.html)。运行环境继续锁定SciPy1.17.1；本报告修正依据来自本项目保存的物理/求解数据，不以第三方项目的效果替代本构想验证。
"""
    (ROOT/"docs/allocator_robustness_report.md").write_text(report,encoding="utf-8")
    files += [Path(__file__),ROOT/"configs/allocator_robustness_plan.json"]
    write(OUT/"provenance.json",dict(source_hashes={str(p.relative_to(ROOT)):hashlib.sha256(p.read_bytes()).hexdigest() for p in files},
        transforms=["finite deterministic cases; no statistical success-rate inference", "common physical timestamp comparison; quaternion sign invariant angle", "old ground trajectories stop at last saved state", "no numerical thresholds changed"],simulation_only=True))
    print(json.dumps(metrics,indent=2))


if __name__=="__main__":main()
