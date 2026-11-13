"""Selection and report only from archived optimization/replay records."""
import argparse
import hashlib
import json
from pathlib import Path
import numpy as np
from offline_pitch_model import ROOT, Case, read, write


def preparation_guard(vehicle, states):
    case=Case(vehicle)
    target=case.xwarm[250]; actual=states[250]
    q=actual[6:10]/np.linalg.norm(actual[6:10])
    r=target[6:10]/np.linalg.norm(target[6:10])
    values=dict(position_m=float(np.linalg.norm(actual[:3]-target[:3])),
        velocity_mps=float(np.linalg.norm(actual[3:6]-target[3:6])),
        attitude_deg=float(np.rad2deg(2*np.arccos(np.clip(abs(q@r),0,1)))),
        body_rate_radps=float(np.linalg.norm(actual[10:13]-target[10:13])))
    passed=values['position_m']<=.02+1e-6 and values['velocity_mps']<=.02+1e-6 and values['attitude_deg']<=.5+1e-5 and values['body_rate_radps']<=.02+1e-6
    return dict(values=values,passed=bool(passed))


def dense_diagnostic(vehicle, folder):
    from experiments.tail_auxiliary.maneuver_baseline import phase_reference
    c=Case(vehicle)
    a=np.load(folder/'physics.npz')['samples']
    rr=[phase_reference(float(t),c.cfg) for t in a[:,0]]
    mask=np.array([r[0] not in ['hover','boost','recovery'] for r in rr])
    x=np.zeros((len(a),c.nx));x[:,:13]=a[:,1:14]
    e=np.asarray(c.err.map(len(a),'serial')(x.T,np.array([[r[1],r[2]] for r in rr]).T))
    return dict(motion_attitude_error_deg=float(np.rad2deg(2*np.arcsin(np.sqrt(np.clip(e[0,mask],0,1)))).max()),
        motion_rate_error_radps=float(np.sqrt(np.maximum(e[1,mask],0)).max()),
        physics_dt_s=read(folder/'conditions.json')['physics_dt_s'],
        semantics='Dense physical samples, diagnostic only; original acceptance remains at 100 Hz')


def phase_ledger(folder):
    tail=np.load(folder/'tail_physics.npz')['samples']
    electrical=np.load(folder/'actuator_physics.npz')['samples']
    dt=read(folder/'conditions.json')['physics_dt_s']
    result={}
    for name,start,end in [('fixed_prefix',0,2.2),('preparation',2.2,2.5),('motion',2.5,3.37),('recovery',3.37,15.37)]:
        mask=(tail[:,0]>=start-1e-9)&(tail[:,0]<end-1e-9)
        result[name]=dict(tail_peak_N=float(tail[mask,2].max()),tail_impulse_Ns=float(tail[mask,2].sum()*dt),
            model_electric_energy_J=float(electrical[mask,16:21].sum()*dt))
    return result


def select(out):
    rows=[];chosen={}
    for v in "ABC":
        valid=[]
        for seed in [0,1]:
            folder=ROOT/f"runs/offline_pitch_{v}{seed}_{read(ROOT/'configs/offline_pitch_plan.json')['formal_batch_suffix']}"
            manifest=read(folder/"manifest.json")
            assert manifest["status"] in ["completed","failed"]
            if (folder/"result.json").exists():
                row=read(folder/"result.json")
                row.update(path=str(folder.relative_to(ROOT)),objective=read(folder/"candidate.json")["objective"])
                if row["validated_candidate"]:valid.append(row)
            else:row=dict(vehicle=v,seed=seed,path=str(folder.relative_to(ROOT)),validated_candidate=False,program_error=True)
            rows.append(row)
        chosen[v]=min(valid,key=lambda r:r["objective"])["path"] if valid else None
    write(out/"selection.json",dict(rows=rows,chosen=chosen,rule="minimum declared objective among independently validated candidates, within each vehicle only"))
    print(json.dumps(dict(chosen=chosen,validated=sum(r["validated_candidate"] for r in rows)),ensure_ascii=False))


def report(out):
    selection=read(ROOT/"runs/offline_pitch_selection_v1/selection.json")
    formal_sources=[read(ROOT/r['path']/'source_hashes.json') for r in selection['rows']]
    formal_plans=[read(ROOT/r['path']/'plan.json') for r in selection['rows']]
    assert all(x==formal_sources[0] for x in formal_sources), 'formal solver source changed within comparison'
    assert all(x==formal_plans[0] for x in formal_plans), 'formal plan changed within comparison'
    halves={}
    for v,path in selection["chosen"].items():
        if path:
            halves[v]=read(ROOT/f"runs/offline_pitch_{v}_half_v1/result.json")
    rows=selection["rows"]
    validated=[r for r in rows if r["validated_candidate"]]
    accepted={}
    for v,h in halves.items():
        d=h["difference"]
        half_folder=ROOT/f'runs/offline_pitch_{v}_half_v1/replay'
        h['preparation_guard']=preparation_guard(v,np.load(half_folder/'control_states.npz')['states'])
        h['dense_diagnostic']=dense_diagnostic(v,half_folder)
        accepted[v]=bool(h["same_pass_classification"] and h["summary"]["passed"] and
            d["position_m"]<=.04 and d["attitude_deg"]<=.4 and d["body_rate_radps"]<=.15 and
            h["summary"]["power_governor_steps"]==0 and h["summary"]["driver_clipped_steps"]==0 and h['preparation_guard']['passed'])
    selected={}
    for v,path in selection['chosen'].items():
        if path:
            selected[v]=dict(summary=read(ROOT/path/'replay/summary.json'),dense_diagnostic=dense_diagnostic(v,ROOT/path/'replay'),phase_ledger=phase_ledger(ROOT/path/'replay'))
    metrics=dict(validated_candidates=len(validated),refinement=halves,refinement_accepted=accepted,
        all_three_fixed_task_pass=all(accepted.get(v,False) for v in "ABC"),selection=selection,selected=selected,
        baseline_embedding=read(ROOT/'runs/offline_pitch_embedding_v1/audit.json'))
    write(out/"derived_metrics.json",metrics)
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig,axs=plt.subplots(1,2,figsize=(11,4.5),layout="constrained")
    baseline=[read(ROOT/f"runs/focused_pitch_middle_v1/focused_pitch_middle_{v}/summary.json")["motion_max_rate_error_radps"] for v in "ABC"]
    xx=np.arange(3)
    axs[0].bar(xx-.18,baseline,width=.36,color="#999999",hatch='//',label="Previous feedback controller")
    for i,v in enumerate("ABC"):
        p=selection["chosen"][v]
        if p:
            s=read(ROOT/p/"replay/summary.json")
            axs[0].bar(i+.18,s["motion_max_rate_error_radps"],width=.36,color="#0072B2",label="Selected 1 ms candidate" if i==0 else None)
        else:axs[0].text(i+.18,.1,"No validated\ncandidate",ha="center",fontsize=8,rotation=90)
    axs[0].axhline(1.5,color="#D55E00",ls="--",label="Original task limit")
    axs[0].set(xticks=xx,xticklabels=["A: original","B: tail off","C: tail enabled"],ylabel="Max body-rate error at 100 Hz (rad/s)",title="Same 0.87 s task / full recovery required",ylim=(0,None))
    axs[0].legend(fontsize=8)
    p=selection["chosen"]["C"]
    if p:
        a=np.load(ROOT/p/"replay/tail_physics.npz")["samples"]
        mask=(a[:,0]>=2.15)&(a[:,0]<=3.8)
        axs[1].plot(a[mask,0]-2.5,a[mask,2],color="#0072B2")
        axs[1].set_ylim(0,max(.05,float(a[mask,2].max())*1.1))
        axs[1].set_title(f"Selected C replay / whole-task peak {a[:,2].max():.4g} N")
    else:axs[1].text(.5,.5,"No independently validated C candidate",transform=axs[1].transAxes,ha="center")
    axs[1].axvline(0,color="#777777",ls=":")
    axs[1].axvline(.87,color="#777777",ls=":")
    axs[1].set(xlabel="Time relative to pitch motion start (s)",ylabel="Actual model tail thrust (N)")
    for ax in axs:ax.grid(axis="y",alpha=.2);ax.spines[["top","right"]].set_visible(False)
    refinement_caption='Refinement accepted: '+', '.join(v for v in 'ABC' if accepted.get(v)) if any(accepted.values()) else 'All selected candidates fail the position refinement gate'
    fig.suptitle("Offline pitch / actual original-Python-plant replay data\n"+refinement_caption+"; simulation only",fontsize=11)
    fig.savefig(ROOT/"figures/offline_pitch.png",dpi=170);fig.savefig(ROOT/"figures/offline_pitch.pdf");plt.close(fig)
    report_rows=[]
    for r in rows:
        if r.get("program_error"):
            report_rows.append(f"| {r['vehicle']} | {r['seed']} | 程序失败 | — | — | — | 否 | 无有效候选 |");continue
        failures=[]
        if not r['trajectory_passed']:failures.append('完整任务未通过')
        if not r['preparation_guard_passed']:failures.append('准备条件越界')
        d=r['prediction_comparison']
        if d is None or any(d[k]>limit for k,limit in [('position_m',.001),('velocity_mps',.001),('attitude_deg',.01),('body_rate_radps',.001),('motor_radps',.001)]):failures.append('预测/重放不一致')
        if r['power_governor_steps'] or r['driver_clipped_steps']:failures.append('物理后备裁限介入')
        report_rows.append(f"| {r['vehicle']} | {r['seed']} | {r['return_status']} | {r['motion_max_tracking_error_deg']:.5f} | {r['motion_max_rate_error_radps']:.5f} | {r['tail_peak_N']:.5g} | {'是' if r['validated_candidate'] else '否'} | {'；'.join(failures) or '—'} |")
    half_rows=[];cost_rows=[];dense_rows=[]
    for v,h in halves.items():
        d=h['difference'];s=selected[v]['summary']
        half_rows.append(f"| {v} | {'是' if h['summary']['passed'] else '否'} | {d['position_m']:.6g} | {d['attitude_deg']:.6g} | {d['body_rate_radps']:.6g} | {'是' if h['preparation_guard']['passed'] else '否'} | {'是' if accepted[v] else '否'} |")
        old=read(ROOT/f'runs/focused_pitch_middle_v1/focused_pitch_middle_{v}/summary.json')
        cost_rows.append(f"| {v} | {old['model_electric_energy_J']:.2f} | {s['model_electric_energy_J']:.2f} | {s['peak_model_electric_W']:.2f} | {s['tail_impulse_Ns']:.6g} |")
        dd=selected[v]['dense_diagnostic'];hd=h['dense_diagnostic']
        dense_rows.append(f"| {v} | {s['motion_max_tracking_error_deg']:.6g} | {dd['motion_attitude_error_deg']:.6g} | {s['motion_max_rate_error_radps']:.6g} | {dd['motion_rate_error_radps']:.6g} | {hd['motion_rate_error_radps']:.6g} |")
    cost_note=''
    if all(v in selected for v in 'ABC'):
        ea,eb,ec=[selected[v]['summary']['model_electric_energy_J'] for v in 'ABC']
        cost_note=f'选中C的全任务模型电能相对B为{100*(ec/eb-1):+.2f}%，相对A为{100*(ec/ea-1):+.2f}%。各序列并非能量最优解；这只是本轮选中轨迹的代价，不能当作构型的最小能耗边界。'
    phase_note=''
    if 'C' in selected:
        ledger=selected['C']['phase_ledger']
        phase_note='C的实际尾桨冲量分别为：准备阶段'+f"{ledger['preparation']['tail_impulse_Ns']:.6g}N·s，动作阶段{ledger['motion']['tail_impulse_Ns']:.6g}N·s，恢复阶段{ledger['recovery']['tail_impulse_Ns']:.6g}N·s。分段电能和峰值见派生JSON。尾桨被使用本身不构成能力净收益证据。"
    decision=("A/B/C在同一0.87s任务下都找到了经原模型与步长检查的离线可行序列。旧B/C失败不能视为该任务的物理能力上限；但B也通过，因此不能把改善归功于第五旋翼，也没有证明更快动作的净收益。" if metrics["all_three_fixed_task_pass"] else "三组各有1ms独立验收通过的候选，但本轮没有任何所选候选通过完整步长门槛：A/B虽在0.5ms仍完成任务，最大位置差分别约0.066/0.340m，均超过0.04m；C最大位置差约0.859m，且0.5ms恢复位置失败。因此完成了算法建模与有限实验，没有完成新的控制方案验证。旧控制器不是所测离散模型的能力上限；尾桨净收益仍未证实。")
    text=f"""# 离线俯仰控制：完整时域优化与独立重放

条件与正式求解：2026-11-11；中断后结果整理与步长复核：2026-11-13。Python仿真，固定0.87s动作；非实时、非实物。

{decision}

## 问题定义与公平性

保留0→+60°→−60°→0，三段旋转180/270/180ms，中间各120ms停留。完整任务15.37s。0–2.2s沿用已有驱动，B/C共用B的准备轨迹且尾桨为零；2.2–15.37s直接优化每10ms的电机驱动，包含尾桨预转和全部恢复。2.5s时的机体状态必须接近共同准备目标（位置/速度各0.02m或m/s、姿态0.5°、角速度0.02rad/s）；这是额外研究约束，不是用户硬件要求。

模型沿用各组质量、重心、惯量、主/尾30/90ms响应、固定180°尾向、4N尾上限、20N主驱动上限和每1ms平均模型电输入300W。所有硬件数值仍是既有仿真参数或研究假设。优化器使用略严格的数值余量，最终验收继续用原阈值。

本轮替换的是控制序列生成方式。旧合推力请求Mg·max(R33,0)和控制器内部限幅没有被误当作物理定律；三组获得相同推力规划自由度。因此任何改善可能来自未来动作规划和合推力策略的共同变化，不能仅归因于预测时域变长。

## 实现与前置验证

Python3.11独立研究环境使用CasADi3.8.2和IPOPT直接多重射击；初次数值开发使用3.7.2，升级记录保留，未改变自主项目环境。预测模型按原1ms解析电机、中点气动力/角动量/电能和四元数归一化RK4构造，保留全三维刚体耦合。A/B为17状态、C为18状态。没有重建显示物理或引入示意动画。

三组历史固定驱动的完整预测重放，位置差小于6e-10m、电能差小于6e-12J；解析雅可比与中心差分误差小于1e-9，后补二阶导数误差小于9e-9。独立调用原仿真组件重放B，验收分类及各关键标量一致。首个preflight在构造矩阵不等式时因CasADi接口语义失败；改为逐元素约束后，v2通过。

第一项A0数值先导（v1）在180s CPU上限结束，准备约束及完整重放失败，保留全部候选；未继续B/C。改用精确Hessian与自适应障碍参数后的v2在底层libcasadi.dll访问冲突0xc0000005后退出，没有候选轨迹。之后仅在独立环境升级CasADi至3.8.2、关闭可选简单边界转换，并以preflight v3重做物理一致性与一/二阶导数核对。A0 v3在180s结束时，动作最大姿态误差约0.038°，但动力学拼接残差积累造成原模型重放位置偏离约1.153m，完整恢复失败，仍不接受。

正式v4因此统一改为600s CPU上限、300次迭代、tol=1e-8、constr_viol_tol=1e-10。物理、任务、目标和初值规则不变。数值修订在产生相应新结果之前记录，但不能伪称整个研究设置都事先确定。未确认底层故障的更细根因，不把软件失败当作物理不可行证据；旧源码、失败目录和系统日志摘录保留。另用两项非平面、三轴角速度与明显非零尾桨的一步积分补查，符号模型与原组件状态/电输入逐项一致。

六项初值求解：每组原轨迹初值及一次确定性执行器扰动初值。相同目标、最大迭代数和CPU预算；没有强制尾桨使用或给尾桨使用奖励。驱动正则项按可用电机数取均值，综合目标只用于组内候选选择，不作为跨构型能力指标。完整计划见`configs/offline_pitch_plan.json`。

## 全部候选

| 组别 | 初值 | 求解器状态 | 重放最大姿态误差 ° | 重放最大角速度误差 rad/s | 尾推力峰值 N | 1ms候选验收 | 未通过原因 |
|---|---:|---|---:|---:|---:|---|---|
{chr(10).join(report_rows)}

“1ms候选验收”要求原任务全部通过、准备阶段守约、预测与原模型重放一致，并且物理后备功率保护器/驱动裁限没有介入；它尚不包括下面的半步长门槛。六项都在600s CPU预算结束，没有一项报告最优性收敛。全部六条1ms重放完成任务，其中四条通过候选验收；B0与C0因预测一致性超限被排除。全部控制指令、状态、功率、尾推力、迭代进展和失败信息均已存档。

每组从验证可行候选中按声明目标选一个，再保持10ms控制序列不变作0.5ms独立重放。详见`runs/offline_pitch_report_v1/derived_metrics.json`；通过计数不能解释为飞行成功概率。

| 组别 | 0.5ms任务通过 | 1/0.5ms最大位置差 m | 最大姿态差 ° | 最大角速度差 rad/s | 半步准备守约 | 完整步长复核通过 |
|---|---|---:|---:|---:|---|---|
{chr(10).join(half_rows)}

步长诊断仍要求完整任务通过、无功率/驱动保护干预，并检查准备条件；位置/姿态/角速度差限值分别0.04m、0.4°、0.15rad/s。三组均因位置差超限失败。逐物理步动作误差另存为诊断，原验收仍用100Hz，未事后改写标准。按有限实验边界，没有追加0.25ms或重新挑选初值来替换失败。

| 组别 | 100Hz姿态误差 ° | 1ms姿态误差 ° | 100Hz角速度误差 rad/s | 1ms角速度误差 rad/s | 0.5ms角速度误差 rad/s |
|---|---:|---:|---:|---:|---:|
{chr(10).join(dense_rows)}

直接优化控制节点可能使100Hz误差远低于节点之间的峰值，不能将前者当连续时间精度。两种采样均披露；本轮没有改变原验收口径。

| 组别 | 旧反馈全任务电能 J | 选中离线全任务电能 J | 模型峰值功率 W | 尾桨冲量 N·s |
|---|---:|---:|---:|---:|
{chr(10).join(cost_rows)}

{cost_note}

旧B/C在该时长没有通过动作，它们的电能仅用于保留原轨迹账本，不作为完成相同任务的节能对照。{phase_note}

上表的离线电能也不能成为已验证的节能结论，因为三组所选序列均未通过完整步长门槛。

记录分类：3项A0数值开发尝试（其中1项原生程序崩溃，没有轨迹）；6项正式初值求解；至多3项所选候选半步长重放；3项历史B重放用于接口核对；2项非零尾桨单步校验。它们不是同一类试验，不能合并成成功率。

![实际Python重放：原控制器与离线候选在同一0.87s动作的角速度误差，以及选中C的尾推力。全部初值与失败仍在上表。](../figures/offline_pitch.png)

## 结论限制

{decision}

C1的误差大于B1，也不能解释成“启用尾桨使物理能力更差”。本次额外读取已保存B1序列，令C的尾转速与驱动恒零，对全部10ms区间做代数核对：B/C机体状态转移与功率差均为0。两组质量、惯量及主旋翼参数相同，因此C的任务可行集合包含B；C1只是这两个初值与有限预算下找到的候选。该核对没有新增优化或C飞行，也不能修复步长失败，见`runs/offline_pitch_embedding_v1`。

下一项应先解决长开环恢复对微小误差的累积：保留已得驱动作为参考，单独设计反馈跟踪或短时滚动预测，并在同一物理精度下复核。C应以B的已知序列和零尾驱动作为可行基线，避免把较差局部候选当构型能力。完成这一门槛之前，不扫描更快动作或增加机构自由度。本轮未实现这些后续控制器。

离线序列利用了已知模型和未来动作，不处理状态扰动后的实时重规划。没有检验实时NMPC、模型不确定性、传感器误差、尾桨动态转向或折叠伸缩。有限初值没有全局最优保证；没有更短时长试验，所以不能据本轮声明扩展机动极限。

正式批次的`replay/conditions.json`沿用原任务配置，其中旧`collective_policy`、`nominal_feedback`和控制器增益等字段只是继承的基准描述；本轮没有调用这些反馈策略。实际输入是`commands.npz`中的10ms固定驱动，执行规则见批次`plan.json`及源码快照；实际物理源提交以`manifest.json`为准。此处明确区分继承元数据和实际执行方式。

## 复现入口

`src/offline_pitch_model.py`只提供优化预测；`src/offline_pitch_run.py`调用现有QuadControl组件做独立重放。原开发工作树及旧仓库未修改。每个批次带源码ZIP、条件和状态。前置检查在`offline_pitch_preflight_v1/v2/v3`，数值开发在`offline_pitch_A0_v1/v2/v3`，正式六项在`offline_pitch_A0_v4`至`C1_v4`，非零尾桨校验在`offline_pitch_tail_transcription_v1`，选中候选在`offline_pitch_selection_v1`，步长诊断在`offline_pitch_A/B/C_half_v1`（仅存在被选中的组）。
"""
    (ROOT/"docs/offline_pitch_report.md").write_text(text,encoding="utf-8")
    files=[ROOT/"configs/offline_pitch_plan.json",ROOT/"src/offline_pitch_model.py",ROOT/"src/offline_pitch_run.py",Path(__file__),ROOT/'requirements.lock.txt',ROOT/'runs/offline_pitch_selection_v1/selection.json',ROOT/'runs/offline_pitch_embedding_v1/audit.json',ROOT/'src/check_offline_baseline_embedding.py']
    batch=ROOT/"runs/focused_pitch_middle_v1"
    files += [batch/"protocol.json",batch/"quad_params.yaml"]
    for v in "ABC":
        folder=batch/f"focused_pitch_middle_{v}"
        files += [folder/p for p in ["conditions.json","summary.json","physics.npz","midpoint_physics.npz","actuator_physics.npz"]]
    for r in rows:
        folder=ROOT/r['path']
        files += [p for p in folder.rglob('*') if p.is_file()]
    for v in halves:
        folder=ROOT/f'runs/offline_pitch_{v}_half_v1'
        files += [p for p in folder.rglob('*') if p.is_file()]
    (out/'analysis_source.py').write_bytes(Path(__file__).read_bytes())
    outputs=[ROOT/'figures/offline_pitch.png',ROOT/'figures/offline_pitch.pdf',ROOT/'docs/offline_pitch_report.md',out/'derived_metrics.json']
    write(out/"provenance.json",dict(hashes={str(f.relative_to(ROOT)):hashlib.sha256(f.read_bytes()).hexdigest() for f in files},
        output_hashes={str(f.relative_to(ROOT)):hashlib.sha256(f.read_bytes()).hexdigest() for f in outputs},
        formal_source_and_plan_identical=True,simulation_only=True))
    print(json.dumps({k:v for k,v in metrics.items() if k not in ["selection","refinement"]},ensure_ascii=False))


if __name__=="__main__":
    ap=argparse.ArgumentParser();ap.add_argument("stage",choices=["select","report"]);args=ap.parse_args()
    out=ROOT/f"runs/offline_pitch_{'selection' if args.stage=='select' else 'report'}_v1";out.mkdir(exist_ok=False)
    (select if args.stage=="select" else report)(out)
