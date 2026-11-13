"""Final read-only synthesis of all numerical repair trials and physical replays."""
import csv
import hashlib
import json
import re
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

ROOT=Path(__file__).resolve().parents[1]
read=lambda p:json.loads(Path(p).read_text(encoding='utf-8'))
index=read(ROOT/'runs/smooth_prespin_continuation_v1/result.json');assert index['status']=='completed'
out=ROOT/'runs/smooth_prespin_report_v1';out.mkdir(exist_ok=False)
names=['A30_old_v2','A30_new_v1','B30_new_v1','C30_new_v1','C30_new_v2','A20_new_v1','B20_new_v1','C20_new_v1']
rows=[];data={};files=[Path(__file__),ROOT/'configs/smooth_prespin_plan.json',ROOT/'configs/smooth_prespin_repair_plan.json',ROOT/'runs/smooth_prespin_continuation_v1/result.json']
for name in names:
    folder=ROOT/'runs'/('smooth_prespin_'+name);r=read(folder/'result.json');s=r['summary'];data[name]=r
    console=(ROOT/'runs'/('smooth_prespin_'+name+'.console.log')).read_text(encoding='utf-8-sig')
    final=lambda label:float(re.search('^'+label+r'.*$',console,re.M).group().split()[-1])
    dual=final('Dual infeasibility');comp=final('Complementarity')
    row=dict(name=name,solver_status=r['return_status'],iterations=r['iterations'],
        task_pass=s['passed'],prediction_pass=r['prediction_passed'],epigraph_gap_J=r['epigraph_gap_J'],valid=r['validated_candidate'],
        unscaled_dual=dual,unscaled_complementarity=comp,
        strict_residual_pass=dual<=1e-8 and comp<=1e-8 and r['max_constraint_violation']<=1e-9,
        actual_energy_J=s['model_electric_energy_J'],completed=s['checks']['completed'],abort_reason=s['abort_reason'],
        tail_peak_N=s['tail_peak_midpoint_thrust_N'],failed_checks=','.join(k for k,v in s['checks'].items() if not v))
    rows.append(row);files.extend([folder/'result.json',folder/'candidate.json',ROOT/'runs'/('smooth_prespin_'+name+'.console.log')])
with (out/'all_trials.csv').open('w',encoding='utf-8',newline='') as f:
    w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
selected={v:('C30_new_v2' if v=='C' else v+'30_new_v1') for v in 'ABC'}
halves={v:read(ROOT/f'runs/smooth_prespin_{v}30_half_v{2 if v=="C" else 1}/result.json') for v in 'ABC'}
energy={v:data[name]['summary']['model_electric_energy_J'] for v,name in selected.items()}
maxstep={key:max(h['difference'][key] for h in halves.values()) for key in ['position_m','attitude_deg','body_rate_radps']}
derived=dict(optimization_calls=len(rows),new_original_plant_candidate_replays=len(rows),half_replays=3,
    accepted_strict30ms=list('ABC'),accepted20ms=[],energy_J=energy,
    C_minus_B_J=energy['C']-energy['B'],C_vs_A_percent=100*(energy['C']/energy['A']-1),max_step_difference=maxstep,
    strict_residual_audit=rows)
(out/'derived.json').write_text(json.dumps(derived,ensure_ascii=False,indent=2),encoding='utf-8')

plt.rcParams.update({'font.family':'DejaVu Sans','font.size':10,'axes.spines.top':False,'axes.spines.right':False,'savefig.dpi':160})
fig,axs=plt.subplots(2,2,figsize=(12,8),layout='constrained')
for name,label,style in [('A30_old_v2','Original positive part','--'),('A30_new_v1','Smooth epigraph','-')]:
    p=ROOT/'runs'/('smooth_prespin_'+name)/'solver_stats.json';files.append(p);s=read(p)['iterations'];x=np.arange(len(s['obj']))
    axs[0,0].plot(x,s['obj'],style,label=label);axs[0,1].semilogy(x,np.maximum(s['inf_du'],1e-16),style,label=label)
axs[0,0].set(xlabel='IPOPT iteration',ylabel='Declared objective',title='A30: same warm start and budget');axs[0,0].legend()
axs[0,1].set(xlabel='IPOPT iteration',ylabel='Reported dual residual',title='Paired numerical convergence');axs[0,1].axhline(1e-8,c='gray',ls=':',lw=1);axs[0,1].legend()
colors={'A':'#0072B2','B':'#D55E00','C':'#009E73'}
for i,v in enumerate('ABC'):
    old=read(ROOT/f'runs/prespin_braking_{v}30s1_v1/result.json')['summary']['model_electric_energy_J']
    axs[1,0].bar(i-.18,old,width=.35,color=colors[v],alpha=.3)
    axs[1,0].bar(i+.18,energy[v],width=.35,color=colors[v])
    axs[1,0].text(i+.18,energy[v]+.7,f'{energy[v]:.3f}',ha='center',fontsize=9)
axs[1,0].set(xticks=[0,1,2],xticklabels=list('ABC'),ylabel='Whole short-task model electricity (J)',title='30 ms: prior candidate (light) / repaired (solid)',ylim=(0,70))
for v,name in selected.items():
    p=ROOT/'runs'/('smooth_prespin_'+name)/'replay/physics.npz';files.append(p);d=np.load(p)
    axs[1,1].plot(d['time_s'],d['states'][:,11],{'A':'-','B':'--','C':':'}[v],color=colors[v],label=v)
axs[1,1].axvspan(.3,.33,alpha=.12,color='gray');axs[1,1].set(xlabel='Python simulation time (s)',ylabel='Body pitch rate (rad/s)',title='Validated30ms physical replays');axs[1,1].legend()
for ax in axs.flat:ax.grid(alpha=.2)
fig.suptitle('Numerical repair of the same preparation / braking / finite-hold task\nSimulation only;20ms attempts failed and remain archived',fontsize=13)
for ext in ['png','pdf']:fig.savefig(ROOT/f'figures/smooth_prespin.{ext}')
plt.close(fig)

table=['| 30ms构型 | 迭代 | 未缩放对偶残差 | 电能 J | 尾推力峰值 N | 双步长 |','|---|---:|---:|---:|---:|---|']
for v,name in selected.items():
    r=data[name];row=next(x for x in rows if x['name']==name)
    table.append(f"| {v} | {r['iterations']} | {row['unscaled_dual']:.3g} | {energy[v]:.9f} | {row['tail_peak_N']:.3g} | {'通过' if halves[v]['passed'] else '失败'} |")
attempts=['| 候选 | 求解器状态 | 实际任务 | 严格残差 | 辅助电能差 J | 候选接受 |','|---|---|---|---|---:|---|']
for r in rows:attempts.append(f"| {r['name']} | {r['solver_status']} | {r['task_pass']} | {r['strict_residual_pass']} | {r['epigraph_gap_J']:.6g} | {r['valid']} |")
report=f'''# 光滑改写、收敛修复与公平基线

2026-11-13。**30ms已知可行工况的数值求解得到修复：A/B/C均满足严格收敛、原物理和双步长门槛。C与B几乎相同，之前C相对B约20.9%的候选耗能优势没有保留下来。20ms仍未找到合格解，其物理能力边界尚未确定。**

本轮固定180°尾向、质量、惯量、电机响应、功率上限、10ms驱动周期和动作验收全部沿用前一批。方法及等价证明见[smooth_prespin_method.md](smooth_prespin_method.md)。原Python提供物理状态和时间，未用优化节点或动画代替重放。

## 已验证结果

{chr(10).join(table)}

C−B电能差约{derived['C_minus_B_J']:.3g}J，C尾推力峰值仅约1.08e−8N，实际退回几乎零尾输入。B经过更充分求解后，从原候选62.112J降至43.519J；旧C候选49.141J不是第五旋翼节能的证据。C的零尾可行集仍完整包含B，已保存动力学/功率等价核对及B实际轨迹引用。

六条原1ms/0.5ms所选30ms物理轨迹均通过；三组最大步长差为位置{maxstep['position_m']:.3g}m、姿态{maxstep['attitude_deg']:.3g}°、角速度{maxstep['body_rate_radps']:.3g}rad/s，未放宽原门槛。当前有限任务中C比所选A多耗电{derived['C_vs_A_percent']:.2f}%，但保持段仍允许下降与不同末态转子储能，不能推广为完整飞行循环效率结论。

## 数值改进的证据

在同一真实轨迹初值和300迭代/120CPU秒预算下，A旧表达式到300次仍未收敛；新表达式57次、约19.45s得到合格解。这个配对支持“表达方式影响这一问题的收敛”，不证明旧失败均由单一因素导致。B新表达式104次得到合格解。全批有限初值、非凸求解仍无全局最优保证。

功率辅助变量改写保持原正部电输入及可行域，前置数值差<1e−12W；雅可比/海森差<4e−9，非功率约束值完全一致。使用已有原物理重放作为初值，避免携带打靶节点的动力学残差。该改写依据[IPOPT光滑性要求](https://coin-or.github.io/Ipopt/)，是成熟数值方法的应用，不是原创飞控算法认定。

## 被独立门槛拦截的一次“成功”

首次C30光滑求解返回`Solve_Succeeded`，但辅助电能多出1.935225J，未缩放对偶残差0.207234，超过本研究的能量一致性要求。原有限批次因此按门槛停止，没有直接扩展20ms。

检查发现：初始尾速已由等式固定为零，又有一条活跃非负界，梯度重合；此外默认绝对对偶/互补容差分别为1和1e−4，严格的相对`tol`并不等于同样严格的绝对残差要求。[IPOPT终止条件](https://coin-or.github.io/Ipopt/OPTIONS.html)

在追加求解前保存`configs/smooth_prespin_repair_plan.json`：仅多做一项C30修复，移除被固定初态完全包含的冗余边界，显式要求绝对对偶及互补残差≤1e−8。所有后续电机界和物理判据不变。梯度重复及剩余约束一致性检查通过。C修复后193次收敛，未缩放驻点残差6.44e−9、互补残差2.57e−11，辅助电能差约3.18e−6J，随后通过半步检查。

A/B的现存日志已满足更严格绝对残差，故只审计、不重复求解。追加修复与原批次分开保留，没有删除C的被拒结果。两项修正共同执行，未单独定量分离冗余约束与终止条件各自的贡献。

## 20ms与全部失败

仅在三组30ms门槛全部通过后，按声明规则将制动输入由30ms压缩为20ms，准备和保持段不变，前向生成初值。A/B各一次可行性恢复失败，最终候选包含负驱动，原重放在遇到无效输入时停止；C一次达到300迭代上限，其原重放虽完成，但多项动作约束、驱动裁剪及功率后备检查失败。未对无效指令事后修补或把短暂重放计成完整动作。

{chr(10).join(attempts)}

总计8次实际优化（原计划上限7次，加1次有记录的C数值修复）、8次最终候选原物理重放（含两项部分失败记录）、3次半步重放。另有一次相对路径处理导致的快照初始化失败，优化和飞行均未开始；该目录`A30_old_v1`完整保留，修复后另用v2。前置计算只用已有数据，没有重复原飞行。

20ms结论仍是“本批未找到合格解”，不是最短时间或不可行性证明。下一步应把20ms问题改作独立的可行性/力矩余量诊断，区分执行器限制、10ms输入周期与局部求解困难；不继续用未经收敛的能耗排名寻找收益。本轮不追加窗口、初值或其他动作，也不作机构与实物有效性判断。

## 交付与复现

![实际重放及求解日志生成的收敛与30ms对照图](../figures/smooth_prespin.png)

图左下浅色为上一批候选、实色为本轮严格核验结果；两个不同批次的初值和预算变化已在正文区分。右下仅展示通过检查的真实30ms轨迹；20ms失败见全表和原始文件，无示意动画。

入口`src/run_smooth_prespin.py`，初始批次`src/smooth_prespin_batch.py`，追加修复/条件扩展`src/continue_smooth_prespin.py`，只读分析`src/analyze_smooth_prespin.py`。索引分别在`runs/smooth_prespin_batch_v1`和`runs/smooth_prespin_continuation_v1`，报告派生值与全候选CSV在`runs/smooth_prespin_report_v1`。每次保存实际输入/状态、源快照、参数、求解日志和哈希；目录只新建，复现须改用新的输出目录。原始物理工作树和其他项目未修改。
'''
(ROOT/'docs/smooth_prespin_report.md').write_text(report,encoding='utf-8',newline='\n')
files += [ROOT/'docs/smooth_prespin_method.md',ROOT/'docs/smooth_prespin_report.md',out/'derived.json',out/'all_trials.csv']
files += [ROOT/f'figures/smooth_prespin.{s}' for s in ['png','pdf']]
(out/'report_hashes.json').write_text(json.dumps({p.relative_to(ROOT).as_posix():hashlib.sha256(p.read_bytes()).hexdigest() for p in set(files)},indent=2),encoding='utf-8')
print(json.dumps({k:v for k,v in derived.items() if k!='strict_residual_audit'},ensure_ascii=False))
