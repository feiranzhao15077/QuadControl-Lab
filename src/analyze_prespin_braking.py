"""Read all declared trials; report and plot saved physical simulation only."""
import csv
import hashlib
import json
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

ROOT=Path(__file__).resolve().parents[1]
read=lambda p:json.loads(Path(p).read_text(encoding='utf-8'))
batch=read(ROOT/'runs/prespin_braking_batch_v1/result.json')
assert batch['status']=='completed','bounded batch must finish before reporting'
ablation=read(ROOT/'runs/prespin_tail_ablation_v1/result.json')
assert ablation['status']=='completed','declared attribution diagnostic must finish'
out=ROOT/'runs/prespin_braking_report_v1';out.mkdir(exist_ok=False)
rows=[];inputs=[ROOT/'runs/prespin_braking_batch_v1/result.json',ROOT/'configs/prespin_braking_plan.json',
    ROOT/'runs/prespin_tail_ablation_v1/result.json',ROOT/'configs/prespin_tail_ablation_plan.json']
for item in batch['solves']:
    path=ROOT/item['path'];r=read(path/'result.json');inputs.append(path/'result.json')
    rows.append(dict(vehicle=r['vehicle'],window_ms=round(r['brake_window_s']*1000),seed=r['seed'],
        solver_success=r['solver_success'],status=r['return_status'],valid=r['validated_candidate'],
        task_pass=r['trajectory_passed'],prediction_pass=r['prediction_passed'],objective=r['objective'],
        energy_J=r['summary']['model_electric_energy_J'],tail_peak_N=r['summary']['tail_peak_midpoint_thrust_N'],
        failed_checks=','.join(k for k,v in r['summary']['checks'].items() if not v),path=item['path']))
with (out/'all_candidates.csv').open('w',encoding='utf-8',newline='') as f:
    writer=csv.DictWriter(f,fieldnames=list(rows[0]));writer.writeheader();writer.writerows(rows)
selected={};comparisons=[]
for item in batch['selected']:
    path=ROOT/item['path'];r=read(path/'result.json')
    half=next(h for h in batch['half'] if h['vehicle']==item['vehicle'] and h['window_ms']==item['window_ms'])
    hr=read(ROOT/half['path']/'result.json');inputs.extend([path/'result.json',ROOT/half['path']/'result.json'])
    selected[(item['vehicle'],item['window_ms'])]=dict(path=path,result=r,half=hr,half_path=ROOT/half['path'])
for ms in [40,30,20]:
    values={v:selected.get((v,ms)) for v in 'ABC'}
    comparisons.append(dict(window_ms=ms,**{f'{v}_energy_J':values[v]['result']['summary']['model_electric_energy_J'] if values[v] else None for v in 'ABC'},
        **{f'{v}_both_steps_pass':bool(values[v] and values[v]['half']['passed']) for v in 'ABC'}))
    row=comparisons[-1]
    row['C_vs_B_energy_percent']=100*(row['C_energy_J']/row['B_energy_J']-1) if row['B_energy_J'] and row['C_energy_J'] else None
    row['C_vs_A_energy_percent']=100*(row['C_energy_J']/row['A_energy_J']-1) if row['A_energy_J'] and row['C_energy_J'] else None
derived=dict(optimization_calls=len(rows),solver_success_count=sum(r['solver_success'] for r in rows),
    valid_candidate_count=sum(r['valid'] for r in rows),comparisons=comparisons,ablation=ablation,
    selected=[dict(vehicle=v,window_ms=ms,path=str(d['path'].relative_to(ROOT)),half_pass=d['half']['passed'],
        phase_energy=d['result']['summary']['phase_energy'],entry_tail_N=d['result']['summary']['brake_entry_tail_thrust_N'],
        peak_tail_N=d['result']['summary']['tail_peak_midpoint_thrust_N'],step_difference=d['half']['difference']) for (v,ms),d in selected.items()])
(out/'derived.json').write_text(json.dumps(derived,ensure_ascii=False,indent=2),encoding='utf-8')

plt.rcParams.update({'font.family':'DejaVu Sans','font.size':10,'axes.spines.top':False,'axes.spines.right':False,'savefig.dpi':180})
colors={'A':'#0072B2','B':'#D55E00','C':'#009E73'};styles={'A':'-','B':'--','C':':'}
fig,axs=plt.subplots(2,2,figsize=(12,8),layout='constrained')
ax=axs[0,0]
for v in 'ABC':
    vr=[r for r in rows if r['vehicle']==v]
    for r in vr:ax.scatter(r['window_ms'],r['energy_J'],marker='o' if r['valid'] else 'x',c=colors[v],alpha=.35,s=25)
    good=[(ms,d) for (vv,ms),d in selected.items() if vv==v]
    ax.plot([ms for ms,d in good],[d['result']['summary']['model_electric_energy_J'] for ms,d in good],styles[v],marker='s',color=colors[v],label=v)
ax.set(xlabel='Scheduled braking window (ms)',ylabel='Whole task model electricity (J)',title='All trials + selected valid candidates',xticks=[20,30,40]);ax.legend()
display=min([ms for ms in [20,30,40] if all((v,ms) in selected for v in 'ABC')],default=40)
for v in 'ABC':
    if (v,display) not in selected:continue
    p=selected[(v,display)]['path']/'replay/physics.npz';inputs.append(p);data=np.load(p);t=data['time_s'];x=data['states']
    axs[0,1].plot(t,x[:,11],styles[v],color=colors[v],label=v)
    axs[1,1].plot(t,x[:,2],styles[v],color=colors[v],label=v)
for ax in [axs[0,1],axs[1,1]]:
    ax.axvspan(.3,.3+display/1000,color='#777777',alpha=.12,label='braking');ax.set_xlabel('Python simulation time (s)');ax.legend()
axs[0,1].set(ylabel='Body pitch rate (rad/s)',title=f'Selected {display} ms trajectories');axs[0,1].axhline(.05,color='gray',lw=.7)
axs[1,1].set(ylabel='Altitude (m)',title=f'Finite hold allows descent ({display} ms)');axs[1,1].axhline(7.5,color='gray',lw=.8,ls='--')
for ms,style in zip([40,30,20],['-','--',':']):
    if ('C',ms) not in selected:continue
    p=selected[('C',ms)]['path']/'replay/tail_physics.npz'
    # Use the actual recorded midpoint thrust, not commanded thrust or a drawn animation.
    if not p.exists():
        raise FileNotFoundError(p)
    inputs.append(p);d=np.load(p);a=d['samples']
    axs[1,0].plot(a[:,0],a[:,2],style,label=f'{ms} ms')
axs[1,0].set(xlabel='Python simulation time (s)',ylabel='Tail midpoint thrust magnitude (N)',title='Selected C: actual tail thrust');axs[1,0].legend()
for ax in axs.flat:ax.grid(alpha=.2)
fig.suptitle('Preparation + pitch braking + finite attitude hold\nOriginal Python 3D simulations; local candidates, no hardware validation',fontsize=13)
for suffix in ['png','pdf']:fig.savefig(ROOT/f'figures/prespin_braking.{suffix}')
plt.close(fig)

table=['| 窗口 ms | A 电能 J | B 电能 J | C 电能 J | C相对B | C相对A | A/B/C双步长通过 |','|---|---:|---:|---:|---:|---:|---|']
fmt=lambda x:'—' if x is None else f'{x:.3f}'
for r in comparisons:
    pct=lambda k:'—' if r[k] is None else f'{r[k]:+.2f}%'
    table.append(f"| {r['window_ms']} | {fmt(r['A_energy_J'])} | {fmt(r['B_energy_J'])} | {fmt(r['C_energy_J'])} | {pct('C_vs_B_energy_percent')} | {pct('C_vs_A_energy_percent')} | {'/'.join('通过' if r[v+'_both_steps_pass'] else '未通过' for v in 'ABC')} |")
details=['| 组/窗口 | 候选来源 | 准备/制动/保持 J | 刹停入口尾推力 N | 峰值尾推力 N | 步长位置差 m |','|---|---|---|---:|---:|---:|']
for (v,ms),d in selected.items():
    s=d['result']['summary'];en=s['phase_energy'];diff=d['half']['difference']
    details.append(f"| {v}/{ms} | {d['path'].name} | {en['preparation_J']:.3f}/{en['braking_J']:.3f}/{en['hold_J']:.3f} | {s['brake_entry_tail_thrust_N']:.6g} | {s['tail_peak_midpoint_thrust_N']:.6g} | {diff['position_m']:.3g} |")
attempts=['| 组/窗口/初值 | 求解状态 | 原任务 | 预测一致 | 有效候选 | 电能 J |','|---|---|---|---|---|---:|']
for r in rows:attempts.append(f"| {r['vehicle']}/{r['window_ms']}/{r['seed']} | {r['status']} | {r['task_pass']} | {r['prediction_pass']} | {r['valid']} | {r['energy_J']:.3f} |")
ablation_table=['| 窗口 ms | 原C半步任务 | 相同主桨指令、尾关闭 | 关闭尾后减少电能 J | 最大姿态差 ° |','|---|---|---|---:|---:|']
for r in ablation['cases']:
    ablation_table.append(f"| {r['window_ms']} | {r['C_half_passed']} | {r['passed']} | {r['energy_saved_J']:.6g} | {r['difference']['attitude_deg']:.6g} |")
passed_windows={v:[r['window_ms'] for r in comparisons if r[v+'_both_steps_pass']] for v in 'ABC'}
lead='；'.join(f"{v}通过{','.join(map(str,passed_windows[v])) or '零'}ms窗口" for v in 'ABC')+'。'
if all(r['passed'] for r in ablation['cases']):
    lead+='保留所选C的四个主桨指令、关闭尾桨之后，所有诊断仍通过相同任务约束。本轮未证明所选轨迹依赖尾桨，也没有证明尾桨扩大了已测刹停时间范围。'
else:
    lead+='部分尾关闭诊断未通过，说明对应固定主桨序列依赖尾输入；这仍不能证明C优于经过充分优化的B。'
report=f'''# 准备—预转—刹停—姿态保持：仿真结果

2026-11-13。{lead}

本轮是固定180°尾向参数下的短时三维离线控制片段，不是完整高难度动作、实时MPC或实物试验。模型和参数身份见[prespin_braking_model.md](prespin_braking_model.md)。

## 条件与结论边界

准备0.3s、制动40/30/20ms、姿态保持0.2s。初始俯仰−0.6rad、角速度2rad/s；尾桨从零开始。A原机，B装机尾关闭，C装机尾允许工作。每组每窗口两初值、180迭代/60CPU秒上限，共{len(rows)}次优化；其中{derived['solver_success_count']}次求解器返回成功、{derived['valid_candidate_count']}项最终候选通过独立原物理和预测一致性检查。两类“成功”不混用。

所选结果使用预声明目标最低的有效候选，C还包含核验过的B零尾驱动回退。下表模型电能计入全部准备时间，采用1ms原Python输出。相对电能差为正表示多耗电。不同窗口的总任务时长也不同，不用跨窗口电能下降宣称效率提升。

{chr(10).join(table)}

以下保留阶段能量及实际尾推力，便于分辨尾电机是否真的预转：

{chr(10).join(details)}

有限时域优化允许下降和降低末态转子储能，终态不是同一悬停平衡。故电能差只适用于这一任务，不能直接当作可重复飞行循环节能收益。所有初/末转子动能、入口机体与转速状态、高度、速度和功率均在原重放summary中。

## 尾输入归因诊断

40ms的C候选能耗低于有限求解预算内找到的B候选，但尾推力几乎为零。观察到这一混淆后，在诊断运行前保存`prespin_tail_ablation_plan.json`，限定最多三项0.5ms重放：主桨指令逐点不变，只将尾驱动置零，装机质量/重心/惯量与任务门槛不变。不额外优化、不修改原18次候选的选取或表格。该补充在原批次之后明确标记，避免将改善主桨指令误记为尾桨收益。

{chr(10).join(ablation_table)}

若关尾仍通过，得到的是同样合格的零尾可行序列，原先C/B的能量差不能当作额外执行器的必要贡献。相反，若关尾失败，也只说明这条固定主桨序列需要尾输入，不能宣称其他零尾序列不存在。全部诊断输出在`runs/prespin_tail_ablation_v1`。

## 数值验证与失败保留

前置解析匀速俯仰解与原Python三组位置/速度误差小于1e−12量级，CasADi与原模型控制节点一致；B/C零尾转移和能量完全一致。该前置恒定驱动工况故意不刹停，完整新任务判定失败，不能统计成动作成功。

开发批次`prespin_braking_preflight_v1`在A轨迹保存之后遇到NumPy布尔值JSON序列化错误，物理原始输出和错误栈保留。只修正类型转换，v2通过后才开展优化，没有修改物理方程和验收容差。

每个最终候选都从相同声明初态用原Python重放，所有失败在下表和`runs/prespin_braking_report_v1/all_candidates.csv`，未删掉较差初值。每组选中候选仅追加一次0.5ms重放；双步长通过仍只表示所测输入的数值与任务门槛通过，不是反馈鲁棒保证。

{chr(10).join(attempts)}

## 数据与复现

![实际Python仿真数据：所有求解候选电能、所选短窗口的角速度/高度、所选C尾推力](../figures/prespin_braking.png)

图中淡色圆点为有效最终候选，叉号为无效最终候选；方块连线是所选有效结果，C可采用B零尾回退。角速度、尾推力和高度均直接读取原物理逐步输出。没有示意动画或实物数据。

计划`configs/prespin_braking_plan.json`；运行调度`src/prespin_braking_batch.py`；单次入口`src/prespin_braking_run.py`。每次保存源码/条件快照、哈希、求解迭代和状态、指令、原物理轨迹及功率/动量账本。批次总索引`runs/prespin_braking_batch_v1/result.json`。图表脚本`src/analyze_prespin_braking.py`只读取已有数据，不重新仿真；输出目录只新建，复现时须选择新报告目录。

本轮不增加其他动作、不调整硬件或门槛、不追加初值/时间窗口。非凸局部求解不证明全局最优；没有找到收益时也不能据此否定所有可转向、伸缩或其他动作方案。
'''
(ROOT/'docs/prespin_braking_report.md').write_text(report,encoding='utf-8',newline='\n')
inputs += [Path(__file__),ROOT/'docs/prespin_braking_model.md',ROOT/'docs/prespin_braking_report.md',out/'all_candidates.csv',out/'derived.json']
inputs += [ROOT/f'figures/prespin_braking.{s}' for s in ['png','pdf']]
(out/'report_hashes.json').write_text(json.dumps({p.relative_to(ROOT).as_posix():hashlib.sha256(p.read_bytes()).hexdigest() for p in set(inputs)},indent=2),encoding='utf-8')
print(json.dumps(derived,ensure_ascii=False),flush=True)
