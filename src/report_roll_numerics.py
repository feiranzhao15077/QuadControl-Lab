"""Report only saved diagnostics; no simulation or optimizer calls."""
import hashlib
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
DATA = ROOT/"runs/roll_numerical_diagnostic_v1"
OUT = ROOT/"runs/roll_numerical_diagnostic_report_v1"


def read(path):
    return json.loads(path.read_text(encoding="utf-8"))


def write(path, obj):
    path.write_text(json.dumps(obj, indent=2, ensure_ascii=False, allow_nan=False), encoding="utf-8")


def main():
    assert read(DATA/"manifest.json")["status"]=="completed"
    OUT.mkdir(exist_ok=False)
    fixed, timeline, frozen = [read(DATA/f"{n}_summary.json") for n in ["fixed","timeline","frozen"]]
    event = timeline["C"]["first_acceptance_mismatch"]["control_index"]
    base = next(r for r in frozen if r["key"]==f"cycle{event}_state0_warm0_dt1000")
    pert = next(r for r in frozen if r["key"]==f"cycle{event}_plus")
    history = read(DATA/"C/timeline.json")
    matching = [r for r in frozen if "_state" in r["key"] and r["state_source"]==r["warm_source"] and r["dt_s"]==[.001,.0005][r["state_source"]]]
    metrics = dict(
        max_archive_driver_replay_error_radps=max(r["archive_comparison"]["driver_max_difference_radps"] for r in matching),
        archive_acceptance_matches=all(r["archive_comparison"]["acceptance_same"] for r in matching),
        original_initial_guess_delta_radps=pert["previous_delta_radps"],
        selected_driver_difference_radps=float(np.max(np.abs(np.array(base["selected"]["driver_radps"])-pert["selected"]["driver_radps"]))),
        original_objective=base["selected"]["objective"], perturbed_objective=pert["selected"]["objective"],
        original_candidate_power_excess_W=[r["power_excess_W"] for r in base["candidates"]],
        c_closed_loop_at_3p1_s=history[-1],
        adjacent_difference_ratios={v:{k:fixed[v]["comparisons"][1][k]/fixed[v]["comparisons"][0][k]
            for k in ["position_m","attitude_deg","body_rate_radps"]} for v in "ABC"})
    write(OUT/"derived_metrics.json", metrics)
    with plt.rc_context({"font.size":10,"axes.spines.top":False,"axes.spines.right":False}):
        fig, axs = plt.subplots(2,2,figsize=(12,8),layout="constrained")
        t = np.array([r["time_s"] for r in history])
        a = np.load(DATA/"C/fixed_1000us.npz")["samples"]
        b = np.load(DATA/"C/fixed_500us.npz")["samples"][::2]
        qa, qb = a[:,7:11], b[:,7:11]
        dot = np.sum(qa*qb,axis=1)/(np.linalg.norm(qa,axis=1)*np.linalg.norm(qb,axis=1))
        difference = np.rad2deg(2*np.arccos(np.clip(np.abs(dot),0,1)))
        axs[0,0].plot(t,[r["attitude_difference_deg"] for r in history],color="#D55E00",label="Archived closed loop",lw=2)
        axs[0,0].plot(a[:,0],difference,color="#0072B2",ls="--",label="Identical held drivers",lw=2)
        axs[0,0].set(title="A. C: 1 ms vs 0.5 ms",ylabel="Attitude difference (deg)",xlabel="Simulation time (s)",ylim=(0,180))
        axs[0,0].legend()
        for v,c,m in [("A","#555555","o"),("B","#D55E00","s"),("C","#0072B2","^")]:
            vals=[r["attitude_deg"] for r in fixed[v]["comparisons"]]
            axs[0,1].plot([0,1],vals,color=c,marker=m,label=v)
        axs[0,1].set(title="B. Fixed drivers: local step refinement",ylabel="Max attitude difference (deg)",ylim=(0,1.15))
        axs[0,1].set_xticks([0,1],["1 vs 0.5 ms","0.5 vs 0.25 ms"])
        axs[0,1].legend(title="Vehicle")
        x=np.arange(5)
        axs[1,0].bar(x-.18,base["selected"]["driver_radps"],width=.36,label="Original seed / fallback",color="#555555")
        axs[1,0].bar(x+.18,pert["selected"]["driver_radps"],width=.36,label="Seed +1e-10 rad/s / accepted",color="#0072B2",hatch="//")
        axs[1,0].set_xticks(x,["Main 1","Main 2","Main 3","Main 4","Tail"])
        axs[1,0].set(title="C. C at 2.56 s: identical state and target",ylabel="Selected driver (rad/s)",ylim=(0,1100))
        axs[1,0].legend(fontsize=9)
        for key,c,ls,label in [("accepted_1ms","#555555","-","1 ms"),("accepted_half","#0072B2","--","0.5 ms")]:
            axs[1,1].step(t,[int(r[key]) for r in history],where="post",color=c,ls=ls,label=label)
        axs[1,1].set(title="D. C: archived solver selection",xlabel="Simulation time (s)",xlim=(2.5,2.8),ylim=(-.15,1.3))
        axs[1,1].set_yticks([0,1],["Fallback","Accepted"])
        axs[1,1].axvline(2.56,color="#777777",ls=":",lw=1)
        axs[1,1].legend(loc="upper right",fontsize=9)
        for ax in axs.flat:ax.grid(axis="y",alpha=.18)
        fig.suptitle("Hard-roll numerical diagnosis / actual saved Python data\nLocal replay 2.50-3.10 s; no new maneuver pass claim",fontsize=13)
        fig.savefig(ROOT/"figures/roll_numerical_diagnostic.png",dpi=170)
        fig.savefig(ROOT/"figures/roll_numerical_diagnostic.pdf")
        plt.close(fig)

    rows = "\n".join(f"| {v} | {fixed[v]['comparisons'][0]['position_m']*1000:.3f} / {fixed[v]['comparisons'][1]['position_m']*1000:.3f} | {fixed[v]['comparisons'][0]['attitude_deg']:.3f} / {fixed[v]['comparisons'][1]['attitude_deg']:.3f} | {fixed[v]['comparisons'][0]['body_rate_radps']:.4f} / {fixed[v]['comparisons'][1]['body_rate_radps']:.4f} |" for v in "ABC")
    eventrows = "\n".join(f"| {v} | {timeline[v]['first_acceptance_mismatch']['time_s']:.2f} | {timeline[v]['first_acceptance_mismatch']['driver_max_difference_radps']:.2f} | {timeline[v]['first_acceptance_mismatch']['attitude_difference_deg']:.3f} | {timeline[v]['first_next_integral_gate_mismatch']:.2f} |" for v in "ABC")
    report=f"""# 强滚转数值分岔：局部诊断结果

_2026-11-11 · Python计算诊断 · 原固定尾桨、控制器与通过标准均未修改_

已定位到一个会干扰构型评价的数值问题：**同一物理状态和目标下，仅改变分配器的初值，就可能切换“接受优化结果/退回旧指令”分支并显著改变输出。** 同时，固定指令重放仍有可见的步长误差。两者需要分别处理，不能将此前C在1ms未触地、0.5ms触地解释成尾桨的真实优劣。

本轮完成9段固定指令物理重放和35次冻结输入的分配器调用，不是44次完整飞行；没有增加动作扫点，也没有更改求解、回退或控制策略。已完成证据整理，关键修复决策仍建议切Astra审查。

## 问题与对照条件

原始失败来自连续+360°滚转、0.30s动作、100Hz控制、300W共同功率预算；A原四旋翼，B加装机构但尾桨关闭，C允许固定180°尾桨工作。尾长20cm、质量/惯量、电机滞后、效率与旋翼惯量等沿用研究假设，不是新硬件要求。

先声明 `configs/roll_numerical_diagnostic.json`，然后进行两类对照：

1. 每组从原1ms轨迹的2.50s状态和步前电机转速开始，冻结原有10ms电机指令序列，在1/0.5/0.25ms下分别重放到3.10s。直接复用原ResponsePlant、SimulationPlant、RK4与功率限制。没有反馈重新分配，初态在该组的三个重放间完全相同。
2. 找到三组在2.50–3.10s窗口首次“接受/回退”不同的时刻，另加C的前一控制周期。对每个时刻组合两条已存轨迹的状态/目标包、上一拍驱动初值和预测步长，共32次调用。再对C首分岔原输入作一次完全相同重放及两个±1e-10rad/s初值扰动，共35次。参数和接受规则完全沿用。仅包裹优化器返回值记录候选约束，没有修改返回结果。

这是看到原失败之后的局部诊断，时段选择与扰动是研究方法，不是用户要求或新的动作合格标准。混合状态包/初值只用于离线分离因素，不是一条可飞行轨迹。上一拍内部归一化初值由JSON中的driver/1000重建；本次8个匹配历史条件的调用，其选中指令与原记录最大差为{metrics['max_archive_driver_replay_error_radps']:.1f}rad/s，接受标志全部相同。

## 固定指令：误差约随步长减半

下表每格依次为1与0.5ms、0.5与0.25ms之间的窗口最大差。在共同时间点直接比较，无插值、无平滑。位置单位为毫米。

| 组别 | 位置差 mm | 姿态差 ° | 角速度差 rad/s |
|---|---:|---:|---:|
{rows}

三组的1ms局部重放状态和电机转速与原轨迹逐项一致（本环境浮点最大差均为0）；所有重放满足300W预算，没有触发额外功率缩放。相邻姿态/角速度差缩小约一半，与当前电机Euler步进及末值推力保持引入的一阶误差相符；这只是本窗口的观测，不是严格阶数证明，也未分离各项误差贡献。

**不能说物理积分已足够准确**：例如C的1/0.5ms姿态差约0.884°，仍高于旧0.4°轨迹诊断限；0.5/0.25ms也约0.442°。这9段开放回放不证明完整闭环或恢复阶段收敛。

原C闭环轨迹在3.10s的姿态差已达{history[-1]['attitude_difference_deg']:.2f}°、位置差{history[-1]['position_difference_m']:.3f}m，明显大于固定指令的局部差异。但两项对照的反馈与初态条件有意不同，因此不能把二者相减并当作各因素的独立贡献。

## 分配器：接受分支先于积分门差异出现

| 组别 | 窗口内首次接受/回退不同 s | 该拍最大指令差 rad/s | 该拍姿态差 ° | 窗口内首次“下拍积分门”不同 s |
|---|---:|---:|---:|---:|
{eventrows}

C在2.56s之前已有小的步长轨迹差异；到该拍，1ms原记录的两初值候选均未通过，改用可行旧指令回退；0.5ms有一个候选被接受。指令最大差99.74rad/s，而进入该拍时的电机转速差仅1.41rad/s。该拍两个积分门都关闭，门标志差异到2.85s才出现。因此，在所查窗口，积分门差异不是初次接受分岔的直接触发，后续影响尚未剥离。

冻结输入后并非“把预测步长减半就能修复”：C原状态/原初值在两个步长都回退；半步长状态/半步长初值则在0.5ms接受、1ms回退。B在同一状态与1ms预测下，仅更换为另一轨迹的初值，也能从回退切到接受。完整交叉结果和每个失败候选均已保存。

## 一个明确的微小初值敏感例

固定C在2.56s的物理状态、请求、1ms预测步长和全部模型参数，仅将上一拍驱动初值的五个分量各加1e-10rad/s，再执行原有裁剪、可行性缩放和两初值求解：

| 项目 | 原初值 | 初值+1e-10rad/s |
|---|---:|---:|
| 选中方式 | 回退 | 接受求解结果 |
| 原加权目标函数值（无量纲） | {base['selected']['objective']:.3f} | {pert['selected']['objective']:.3f} |
| 第一主轴请求力矩 Nm | {base['input_requested_wrench'][3]:.6f} | {pert['input_requested_wrench'][3]:.6f} |
| 预测实现滚转力矩 Nm | {base['selected']['predicted_wrench'][3]:.6f} | {pert['selected']['predicted_wrench'][3]:.6f} |

两种输出的最大驱动差为**{metrics['selected_driver_difference_radps']:.3f}rad/s**。这里改变的是求解初值，真实电机状态没有扰动；证明当前求解加回退规则在此输入附近敏感，不证明飞机受到同量级物理扰动就会失稳。完全相同输入的额外重放得到完全相同结果，负向微扰仍回退。原问题的滚转请求约3.390Nm，而接受结果也只预测到约2.435Nm，故解决数值问题后仍可能存在执行器/功率限制，不能预告强动作会通过。

原初值两个被拒候选的功率超量约为{metrics['original_candidate_power_excess_W'][0]:.6g}W和{metrics['original_candidate_power_excess_W'][1]:.6g}W，且均为SLSQP状态8。它们数值很小，但超过当前规定，**本轮没有直接放行或放宽功率约束**。新接受候选仍通过原约束。已有源码中状态8是线搜索方向导数问题，状态9是迭代上限；不能把这些求解终止状态直接解释为物理任务不可行。[SciPy v1.17.1源码](https://github.com/scipy/scipy/blob/v1.17.1/scipy/optimize/_slsqp_py.py)

SciPy文档说明ftol同时影响多类最优性/终止检查；本实验还额外要求候选满足自定义可行性检查。本轮只核对其含义，没有更换优化库、调整容差或把全局最优性当作已证明。[SciPy SLSQP说明](https://docs.scipy.org/doc/scipy/reference/optimize.minimize-slsqp.html) 在线说明为当前版本，实际运行锁定SciPy1.17.1，状态含义以上述同版本源码为准。

![实际数据诊断图：C闭环与固定指令的姿态差、三组相邻步长误差、微小初值改动后的驱动输出，以及原记录的求解接受与回退时序。](../figures/roll_numerical_diagnostic.png)

图中所有曲线和柱均来自保存的Python数据；A面板是不同反馈条件的对照，B面板连接三个确定性案例的离散误差值，无统计误差条；D面板按10ms指令保持画阶梯。未模拟实物、未生成示意飞行动画。

## 交付与下一项决策

本轮必要检查通过：9段数据有限、同刻可比、功率约束满足；三段原步长回放与历史一致；35次分配最终输出均满足旧约束；完全相同的冻结输入重放一致。未重复已有全部测试或整批飞行。

初次启动诊断脚本有一个未闭合括号的SyntaxError，在任何诊断批次/物理计算创建前退出；修正后执行成功。该开发失败记入实验日志，未覆盖任何既有仿真失败。

- 诊断计划：`configs/roll_numerical_diagnostic.json`。
- 原始诊断：`runs/roll_numerical_diagnostic_v1`，含9段状态/电机/功率、35个冻结输入/完整候选、时间线、条件、源码ZIP、输入哈希和验证。
- 派生展示：`runs/roll_numerical_diagnostic_report_v1`，含指标、来源与图表变换记录。
- 复现代码：`src/diagnose_roll_numerics.py`、`src/report_roll_numerics.py`；运行器拒绝覆盖既有目录，重跑应使用新的批次目录。
- 原控制/物理工作树本轮没有修改，尾部单旋翼构想继续保留。

**建议Astra接手的下一项应是分配器数值稳健性审查，先于新动作和完整MPC。** 具体先审查目标/约束缩放、可行性证据与终止状态的关系、如何保存更优可行候选并避免回退输出突变；再选择物理离散精度与闭环收敛验证办法。不能只放宽功率或动作通过标准。若要比较新数值策略，应对A/B/C一视同仁，用这些已存分岔输入作回归，再做少量闭环对照。

现有证据足以说明强滚转结果含明显算法敏感性；不足以认定全部触地由此造成，也不足以断言尾桨无效或修复后必然有收益。这里停在修复设计之前。
"""
    (ROOT/"docs/roll_numerical_diagnostic_report.md").write_text(report,encoding="utf-8")
    files=list(DATA.rglob("*.json"))+list(DATA.rglob("*.npz"))+[Path(__file__)]
    write(OUT/"provenance.json",dict(
        sources={str(p.relative_to(ROOT)):hashlib.sha256(p.read_bytes()).hexdigest() for p in files},
        transforms=["common-timestamp quaternion angular distance, sign invariant", "window maxima without interpolation or smoothing", "100Hz acceptance plotted as held steps", "fixed deterministic examples; no inferential uncertainty bars"],
        destination="local engineering research report; no journal requirements claimed",
        simulation_only=True, hardware_validation=False))
    print(json.dumps(metrics,ensure_ascii=False,indent=2))


if __name__=="__main__":main()
