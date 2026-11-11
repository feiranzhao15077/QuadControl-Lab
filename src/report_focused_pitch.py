"""Bounded research decision from archived midpoint roll and pitch traces."""
import hashlib
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

ROOT=Path(__file__).resolve().parents[1]
OUT=ROOT/"runs/focused_pitch_report_v1"
read=lambda p:json.loads(p.read_text(encoding="utf-8"))


def write(p,x):p.write_text(json.dumps(x,indent=2,ensure_ascii=False,allow_nan=False),encoding="utf-8")


def main():
    roll=ROOT/"runs/focused_roll_analysis_v1";pitch=ROOT/"runs/focused_pitch_analysis_v1"
    rows=read(pitch/"summary.json");pairs=read(pitch/"step_pairs.json");rollpairs=read(roll/"step_pairs.json")
    analysis=[roll,pitch]
    pitch_gate=read(pitch/"gate.json")
    roll_gate=read(roll/"gate.json")
    for kind in ["roll","pitch"]:
        q=ROOT/f"runs/focused_{kind}_quarter_analysis_v1"
        if q.exists():
            analysis.append(q)
            if kind=="pitch":
                rows+=read(q/"summary.json");pairs+=read(q/"step_pairs.json")
                pitch_gate=read(q/"gate.json")
            else:
                rollpairs+=read(q/"step_pairs.json")
                roll_gate=read(q/"gate.json")
    assert all(read(d/"validation.json")["all_passed"] for d in analysis)
    assert pitch_gate["convergence_passed"] and roll_gate["convergence_passed"], "No capability decision before declared numerical gates pass"
    OUT.mkdir(exist_ok=False)
    positive=[r for r in rows if r["batch"] in ["slow","middle","fast"]]
    minimum={v:min((r["scheduled_motion_s"] for r in positive if r["vehicle"]==v and r["passed"]),default=None) for v in "ABC"}
    capability_gain=minimum["C"] is not None and all(minimum[v] is None or minimum["C"]<minimum[v]-1e-9 for v in "AB")
    comparisons=[]
    for batch in ["slow","middle","fast","reverse"]:
        r={v:next(x for x in rows if x["batch"]==batch and x["vehicle"]==v) for v in "ABC"}
        comparisons.append(dict(batch=batch,C_minus_A_tracking_deg=r["C"]["tracking_deg"]-r["A"]["tracking_deg"],
            C_minus_B_tracking_deg=r["C"]["tracking_deg"]-r["B"]["tracking_deg"],
            C_minus_A_rate_radps=r["C"]["rate_error_radps"]-r["A"]["rate_error_radps"],
            C_minus_B_rate_radps=r["C"]["rate_error_radps"]-r["B"]["rate_error_radps"],
            C_over_A_energy_percent=(r["C"]["energy_J"]/r["A"]["energy_J"]-1)*100,
            C_over_B_energy_percent=(r["C"]["energy_J"]/r["B"]["energy_J"]-1)*100))
    # Compare observed scalar metric changes with refinement, not a formal bound.
    middle={v:next(r for r in rows if r["batch"]=="middle" and r["vehicle"]==v) for v in "ABC"}
    half={v:next(r for r in rows if r["batch"]=="half" and r["vehicle"]==v) for v in "ABC"}
    metrics=dict(positive_shortest_sampled_pass_s=minimum,sampled_capability_gain=capability_gain,
        pitch_flights=len(rows),pitch_passes=sum(r["passed"] for r in rows),
        pitch_tail_peak_N=max(r["tail_peak_N"] for r in rows),
        energy_C_over_A_percent_range=[min(r["C_over_A_energy_percent"] for r in comparisons),max(r["C_over_A_energy_percent"] for r in comparisons)],
        numerical_pitch_gate=pitch_gate,
        numerical_roll_gate=roll_gate,
        observed_middle_tracking_step_change_deg={v:abs(middle[v]["tracking_deg"]-half[v]["tracking_deg"]) for v in "ABC"},
        observed_middle_rate_step_change_radps={v:abs(middle[v]["rate_error_radps"]-half[v]["rate_error_radps"]) for v in "ABC"},
        comparisons=comparisons)
    write(OUT/"derived_metrics.json",metrics);write(OUT/"all_pitch_rows.json",rows)
    with plt.rc_context({"font.size":10,"axes.spines.top":False,"axes.spines.right":False}):
        fig,axs=plt.subplots(1,2,figsize=(11.5,4.8),layout="constrained")
        for v,color,marker,ls in [("A","#555555","o",":"),("B","#D55E00","s","--"),("C","#0072B2","^","-")]:
            rr=sorted([r for r in positive if r["vehicle"]==v],key=lambda r:r["scheduled_motion_s"])
            axs[0].plot([r["scheduled_motion_s"] for r in rr],[r["rate_error_radps"] for r in rr],color=color,marker=marker,ls=ls,label=v)
            rv=next(r for r in rows if r["batch"]=="reverse" and r["vehicle"]==v)
            x="ABC".index(v)
            axs[1].bar(x-.18,middle[v]["rate_error_radps"],width=.36,color=color,edgecolor="black",label="Positive" if v=="A" else None)
            axs[1].bar(x+.18,rv["rate_error_radps"],width=.36,color=color,edgecolor="black",hatch="//",label="Reversed" if v=="A" else None)
        axs[0].set(xlabel="Scheduled positive reversal duration (s)",ylabel="Max body-rate tracking error (rad/s)",title="A. Same power and acceptance / sampled durations")
        axs[0].set_xticks([.80,.87,.94]);axs[0].legend()
        axs[1].set(xticks=[0,1,2],xticklabels=["A: original","B: tail off","C: tail enabled"],ylabel="Max body-rate tracking error (rad/s)",title="B. Direction check / 0.87 s")
        axs[1].legend()
        for ax in axs:
            ax.axhline(1.5,color="#777777",ls="-.",label="Acceptance threshold");ax.grid(axis="y",alpha=.2);ax.set_ylim(bottom=0)
        fig.suptitle("Focused pitch reversal / actual Python simulation data\nStep convergence checked; thresholds and nominal mass/power assumptions retained",fontsize=12)
        fig.savefig(ROOT/"figures/focused_pitch.png",dpi=170);fig.savefig(ROOT/"figures/focused_pitch.pdf");plt.close(fig)
    def table(rs):
        return "\n".join(f"| {r['batch']} | {r['vehicle']} | {r['physics_dt_s']*1000:g} | {r['tracking_deg']:.4f} | {r['rate_error_radps']:.4f} | {r['brake_rate_radps']:.4f} | {r['tail_peak_N']:.6f} | {'通过' if r['passed'] else '、'.join(r['failed_checks'])} |" for r in rs)
    def pairtable(ps):return "\n".join(f"| {p['vehicle']} | {p['position_m']:.6f} | {p['attitude_deg']:.6f} | {p['body_rate_radps']:.6f} | {'通过' if p['within_old_diagnostic_limits'] else '未通过'} |" for p in ps)
    decision=("本轮出现比A/B更短的合格样本，可保留为条件性候选；在质量和响应参数敏感性完成前，不推进机构设计。" if capability_gain else "本轮没有找到尾桨工作组相对原四旋翼的更短合格样本。按事先约定，暂停当前固定180°尾桨提升特技极限的路线，整理边界与负结果；不继续为寻找正结果增加机构复杂度或密集扫点。")
    short_table="\n".join(f"| {v} | {format(minimum[v], '.2f') if minimum[v] is not None else '未有通过'} |" for v in "ABC")
    comp_table="\n".join(f"| {r['batch']} | {r['C_minus_A_tracking_deg']:+.5f} | {r['C_minus_B_tracking_deg']:+.5f} | {r['C_minus_A_rate_radps']:+.5f} | {r['C_minus_B_rate_radps']:+.5f} | {r['C_over_A_energy_percent']:+.2f}% |" for r in comparisons)
    report=f"""# 聚焦验证：数值精度与俯仰反转净收益

_2026-11-11 · Python仿真 · 保留单尾桨原始构想 · 条件性结论_

{decision}

本轮先解决既有数值精度问题，再完成{len(rows)}次俯仰反转/制动对照。成功与失败、源码、条件及执行器记录全部保存。没有降低300W模型功率预算、跟踪精度或恢复标准。

## 判断范围与参数来源

用户要求仍是大角度、短时倒飞与复杂动作，且只能计算机模拟。原四旋翼来自既有模型；20cm尾长、72.7g装机质量、固定180°方向、4N尾推力、主/尾30/90ms响应与旋翼惯量/效率是沿用的研究假设。当前尾桨固定，**没有验证空中转向、伸缩或折叠**。

本轮的明确问题是：计入新增质量、重心、惯量和三轴补偿后，C能否比原机A及装机尾桨关闭B更快完成同一俯仰反转？主指标是“最短已测合格动作时长”；能耗、误差和高度是代价/辅助指标。单个小指标改善不替代完整动作通过。

A为1 kg原机；B/C均加装72.7 g，俯仰惯量从0.0073367增加到0.008832872 kg·m²，约增加20.4%，重心后移约8.19 mm。B/C之间质量和惯量相同，差别在于是否允许尾桨工作；A保留原机参数，代表不加装的实际选择。三组使用同一300 W模型预算和验收标准，不把A与B/C描述为等质量。

## 数值方案与验证

原电机Euler与末值推力保持模型原样保留。新模型用恒定驱动下的解析解 `omega(t)=u+(omega0-u)exp(-t/tau)` 更新电机端点，用解析中点转速计算主尾推力及阻力矩，再由原刚体RK4积分。旋翼角动量使用中点H及准确的端点变化ΔH/dt，体轴角速度与H的叉乘仍在每个RK阶段计算。该组合预期为二阶，不声称整个耦合系统为四阶。

模型电输入账本为 `max(0,kQ*omega_mid^3+Δ(0.5J*omega²)/dt)/eta`，每步累计P·dt，制动不返还供电能量。限制的是**每物理步的模型平均输入功率**，不是已经标定或证明的瞬时电池电流限制。预测器使用同一离散式和解析雅可比；原目标、权重、反馈增益与10ms周期保持，物理后备限制器也独立检查预算。

12项针对性测试通过：解析电机解与SciPy零阶保持离散及步长细分一致，预测雅可比与实际电机/角动量/能量匹配，功率后备限制有真实驱动作用，带解析解的竖直运动在步长减半时误差约缩小4倍，旧运行器测试通过。[SciPy零阶保持离散说明](https://docs.scipy.org/doc/scipy/reference/generated/scipy.signal.cont2discrete.html)

初次附带旧pytest测试时，研究虚拟环境缺少pytest，记录了导入失败；随后仅在研究环境安装固定pytest8.3.5并更新依赖锁定，12项检查通过。没有宣称失败的首次调用通过。

以之前最敏感的0.30s强滚转作1/0.5ms闭环门槛，6次运行仍动作失败，但三组轨迹差均满足原位置0.04m、姿态0.4°、角速度0.15rad/s要求：

| 组别 | 最大位置差 m | 最大姿态差 ° | 最大角速度差 rad/s | 原数值门槛 |
|---|---:|---:|---:|---|
{pairtable(rollpairs)}

这是指定轨迹和步长的诊断通过，不是所有状态、所有未知参数的收敛证明，也不把数值修正算成尾桨构型收益。

## 俯仰试验条件与结果

正向路径0→+60°→−60°→0，中间两次各120ms停留。三段旋转分别为200/300/200ms、180/270/180ms、160/240/160ms，加上停留，总时长0.94/0.87/0.80s。旋转段按1/0.9/0.8统一缩放，所有段落对齐100Hz控制时刻。

正向三档分别运行A/B/C；0.87s再做反向路径0→−60°→+60°→0的A/B/C；正向0.87s再作A/B/C半步长检查。没有优化某组专属参考或反馈增益。沿用8m起始、预爬升、12s恢复及原判据：动作姿态误差≤10°、角速度误差≤1.5rad/s、停留后段角速度≤1rad/s、行程误差≤20°，另有高度和完整恢复限制。

| 组别 | 正向最短已测合格时间 s |
|---|---:|
{short_table}

这里是离散样本，不是精确最短时间。没有排除未采样的小范围或别的控制策略可能产生收益。

| 批次 | 组别 | 步长 ms | 最大姿态误差 ° | 最大角速度误差 rad/s | 停留后段角速度 rad/s | 尾推力峰值 N | 结果/未过判据 |
|---|---|---:|---:|---:|---:|---:|---|
{table(rows)}

## 数值分辨率与代价

正向0.87s的步长比较独立于动作通过，沿用原数值门槛：

| 组别 | 最大位置差 m | 最大姿态差 ° | 最大角速度差 rad/s | 原数值门槛 |
|---|---:|---:|---:|---|
{pairtable(pairs)}

以下差值为C减A或B，负的误差差值才表示该误差更小；能耗百分比为C相对A完整任务的模型电输入差，不是实测续航。

| 批次 | C−A姿态误差 ° | C−B姿态误差 ° | C−A角速度误差 rad/s | C−B角速度误差 rad/s | C相对A模型电能 |
|---|---:|---:|---:|---:|---:|
{comp_table}

本轮尾桨在现有分配策略下几乎未使用，模型峰值仅{metrics['pitch_tail_peak_N']:.3g} N。C与B最大角速度误差的差别约为微小数值量，远小于0.87s步长减半时约0.001rad/s的指标变化，不能当作可分辨收益。相对A的完整任务模型电能增加约{metrics['energy_C_over_A_percent_range'][0]:.2f}–{metrics['energy_C_over_A_percent_range'][1]:.2f}%，主要体现装机代价，不能解释为尾桨自身消耗了这些额外电能。

这说明当前“参数＋固定方向＋控制策略”组合未获得净收益；它不能区分几何本身缺乏潜力与现有短时域分配未能利用潜力，也没有证明所有控制策略下的最优能力边界。

半步长造成的各组指标变化另存`derived_metrics.json`，只作为观测到的数值分辨率，不冒充统计置信区间或严格误差界。尾推力低值仍是厂家单点平方律的模型外推，不能当作真实电机能实现这种微小推力的证明。

![实际Python数据：三档正向反转的角速度跟踪误差，以及0.87s正反方向A/B/C比较。1.5rad/s是既定判据；完整结果还须满足其余全部要求。](../figures/focused_pitch.png)

全部新轨迹独立核对时钟、电机解析步进、端点连续性、主尾推力矩、角动量、模型功率/累计能量、预测电机转速及抽样刚体RK4重放。初批滚转的兼容性主轴功率代理曾混用中点阻力矩和末端转速，仅影响旧代理日志；独立的推进电能、动力学和判据不受影响，已保留并单独注释。进入俯仰前已修正该代理日志，中点主轴功率及累计代理能量也进入俯仰审计。

## 研究决定与边界

{decision}

当前结论限定于这组参数、固定方向与现有控制方法。原可转向/可伸缩构想继续保留；未验证的自由度不能据本轮宣判无效，也不能凭“也许有用”自动扩大投入。将来若重启，应先提出具体的新作用机制及同条件可检验预测，例如转向如何改变力矩/合力限制，而不是仅增加零件或美化动画。

如果没有可分辨净收益，本轮成果仍是可复现的条件范围、失败边界和数值验证材料；它不支持“已证明创新性”“实物更灵活”或“已解决倒飞”的说法。

## 记录与复现

- 事先方案：`configs/focused_pitch_plan.json`；生成配置：`src/prepare_focused_pitch.py`。
- 新实验代码：独立工作树`experiments/tail_auxiliary/midpoint_response.py`；原物理及旧分配实验继续保留。
- 前置测试及代理日志注释：`runs/focused_preflight_v1`。
- 精度门槛：`runs/midpoint_roll_base_v1`、`midpoint_roll_half_v1`；审计`runs/focused_roll_analysis_v1`。
- 俯仰原始数据：`runs/focused_pitch_slow_v1`、`middle_v1`、`fast_v1`、`reverse_v1`、`half_v1`（均带完整前缀）；审计`runs/focused_pitch_analysis_v1`。
- 派生结论与图表来源：`runs/focused_pitch_report_v1`。所有批次有条件、成功/失败、源码ZIP及哈希；输出目录不覆盖旧批次。

本轮所有工作限定在独立研究目录/工作树，没有修改自主穿林开发仓库或旧仓库，也没有实物验证。
"""
    (ROOT/"docs/focused_pitch_decision_report.md").write_text(report,encoding="utf-8")
    files=[Path(__file__),ROOT/"configs/focused_pitch_plan.json"]+[f for d in analysis for f in d.glob("*.json")]
    write(OUT/"provenance.json",dict(source_hashes={str(f.relative_to(ROOT)):hashlib.sha256(f.read_bytes()).hexdigest() for f in files},
        transforms=["positive sampled shortest pass only; no interpolation of capability", "C-minus-A/B same-case metric differences", "energy ratios for completed equal-duration tasks", "all failures retained; deterministic cases not statistical success rates"],simulation_only=True))
    print(json.dumps(metrics,ensure_ascii=False,indent=2))


if __name__=="__main__":main()
