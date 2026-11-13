"""Gate and report only from completed original-plant feedback runs."""
import argparse
import hashlib
from pathlib import Path
import numpy as np
from offline_pitch_model import ROOT,read,write
from offline_pitch_run import trajectory_difference
from analyze_offline_pitch import dense_diagnostic


def gate(out):
    rows={}
    for v in 'ABC':
        a,b=[ROOT/f'runs/feedback_tracking_{v}_{label}_v1' for label in ['1ms','half']]
        ra,rb=[read(p/'result.json') for p in [a,b]]
        assert all(read(p/'manifest.json')['status']=='completed' for p in [a,b])
        xa,xb=[np.load(p/'replay/control_states.npz')['states'] for p in [a,b]]
        d=trajectory_difference(xa,xb) if xa.shape==xb.shape else None
        passed=bool(d is not None and ra['nominal_gate_passed'] and rb['nominal_gate_passed'] and
            ra['zero_error_reproduction_passed'] and d['position_m']<=.04 and d['attitude_deg']<=.4 and d['body_rate_radps']<=.15)
        rows[v]=dict(passed=passed,difference=d,one_ms=ra,half=rb)
    source_hashes=[read(ROOT/f'runs/feedback_tracking_{v}_{label}_v1/source_hashes.json') for v in 'ABC' for label in ['1ms','half']]
    assert all(s==source_hashes[0] for s in source_hashes), 'nominal source changed across runs'
    result=dict(all_nominal_passed=all(r['passed'] for r in rows.values()),rows=rows,nominal_sources_identical=True)
    write(out/'gate.json',result)
    print({v:dict(passed=r['passed'],difference=r['difference']) for v,r in rows.items()})


def report(out):
    g=read(ROOT/'runs/feedback_tracking_gate_v1/gate.json')
    old=read(ROOT/'runs/offline_pitch_report_v1/derived_metrics.json')
    rows=[];plot_data={};dense={};stress={}
    for v,r in g['rows'].items():
        p=ROOT/f'runs/feedback_tracking_{v}_half_v1/replay'
        s=read(p/'summary.json');d=r['difference']
        dense[v]=dense_diagnostic(v,p)
        rows.append(f"| {v} | {'是' if s['passed'] else '否'} | {old['refinement'][v]['difference']['position_m']:.6g} | {d['position_m']:.6g} | {d['attitude_deg']:.6g} | {s['final_window_max']['position_error_m']:.6g} | {r['half']['max_correction_radps']:.6g} | {'是' if r['passed'] else '否'} |")
        plot_data[v]=dict(open_loop_difference_m=old['refinement'][v]['difference']['position_m'],feedback_difference_m=d['position_m'],
            half_summary=s)
    if g['all_nominal_passed']:
        for mode in ['off','on']:
            folder=ROOT/f'runs/feedback_tracking_C_pulse_{mode}_v1'
            stress[mode]=dict(result=read(folder/'result.json'),summary=read(folder/'replay/summary.json'))
    decision='三组均通过本轮原任务、准备与步长门槛，已有轨迹上的反馈抑制了所测开环恢复漂移。' if g['all_nominal_passed'] else '本轮未通过全部反馈基础门槛；不进入制动性能扫描，保留失败并先处理原因。'
    metrics=dict(gate=g,plot_data=plot_data,dense=dense,disturbance=stress,decision=decision,tail_benefit_established=False)
    write(out/'metrics.json',metrics)
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig,axs=plt.subplots(1,2,figsize=(11,4.5),layout='constrained')
    xx=np.arange(3)
    vals=[plot_data[v] for v in 'ABC']
    axs[0].bar(xx-.18,[r['open_loop_difference_m'] for r in vals],width=.36,color='#999999',hatch='//',label='Previous open loop')
    axs[0].bar(xx+.18,[r['feedback_difference_m'] for r in vals],width=.36,color='#0072B2',label='TVLQR feedback')
    axs[0].axhline(.04,color='#D55E00',ls='--',label='Unchanged 0.04 m limit')
    axs[0].set(xticks=xx,xticklabels=['A: original','B: tail off','C: tail enabled'],yscale='log',ylabel='Max 1 / 0.5 ms position difference (m)',title='Same references and physical limits')
    axs[0].legend(fontsize=8)
    for folder,label,color,style in [
        (ROOT/'runs/offline_pitch_C1_v4/replay','1 ms reference','#555555','--'),
        (ROOT/'runs/offline_pitch_C_half_v1/replay','Previous open loop, 0.5 ms','#D55E00',':'),
        (ROOT/'runs/feedback_tracking_C_half_v1/replay','TVLQR, 0.5 ms','#0072B2','-')]:
        a=np.load(folder/'control_states.npz');t=a['time_s'];x=a['states'];mask=t>=14.37
        axs[1].plot(t[mask],np.linalg.norm(x[mask,:3]-[0,0,8],axis=1),label=label,color=color,ls=style)
    axs[1].axhline(.5,color='#000000',ls='-.',label='Position recovery limit')
    axs[1].set(xlabel='Python simulation time (s)',ylabel='Distance from initial position (m)',title='C: final recovery window')
    axs[1].legend(fontsize=8)
    for ax in axs:ax.grid(axis='y',alpha=.2);ax.spines[['top','right']].set_visible(False)
    fig.suptitle('Local trajectory feedback / actual original-Python-plant data\nIdeal-state simulation; no tail-benefit or hardware claim',fontsize=11)
    fig.savefig(ROOT/'figures/feedback_tracking.png',dpi=170);fig.savefig(ROOT/'figures/feedback_tracking.pdf');plt.close(fig)
    stress_text='按门槛未执行扰动扩展。'
    if stress:
        off,on=[stress[m]['summary'] for m in ['off','on']]
        stress_text=f"按预声明，仅对C施加Body y方向0.01N·m、3.15–3.25s的力矩脉冲，保持0.5ms物理步长与同一参考；控制器没有脉冲预览。无反馈任务{'通过' if off['passed'] else '失败'}（abort={off['abort_reason']}），有反馈任务{'通过' if on['passed'] else '失败'}（abort={on['abort_reason']}）。它是一个确定性局部扰动样本，不能称鲁棒稳定性证明。"
    text=f'''# 已有离线轨迹的反馈跟踪验证

2026-11-13 · Python真实时间步进 · 理想全状态反馈 · 无实物验证

{decision} 本轮没有重新优化动作、加速动作或改变尾部机构，不能据此认定第五旋翼有净收益。

## 条件与方法

仍为0.87s俯仰反转、15.37s完整任务、300W逐物理步模型功率；准备与原动作/恢复标准不变。复用A0/B1/C1的**原模型1ms重放状态**及驱动作为参考，避免使用有拼接误差的优化节点。0–2.2s保持原输入，之后每10ms使用理想机体与实际旋翼状态进行反馈。A/B/C使用相同误差尺度和代价规则。

沿参考轨迹，以三维四元数局部误差、位置/速度/角速度/电机转速误差构造16/17维线性化，反向求有限时域离散Riccati方程，执行 `u=u_ref−100K·e_scaled`。误差尺度为0.1m、0.2m/s、2°、0.5rad/s、100rad/s；机体代价对角1、电机0.01、输入1、终端倍数100，均为研究选择。限幅与预测功率缩放逐次记录。采用有限终端代价，未证明饱和非线性系统的全局或无限时间稳定性。方法参考[MIT作者课程TVLQR与局部轨迹反馈](https://underactuated.mit.edu/lqr.html)，本轮不宣称原创控制算法。

新代码位于独立研究根分支`research/feedback-tracking`。原物理工作树`9488385`未修改；原重放入口只增加可选反馈回调、实际驱动日志和失败保存。Python继续负责状态推进和时间，展示读取保存数据。

## 校验与全部名义结果

三组局部导数对中心差分最大误差<2.6e-8，q/−q误差为0，功率预测与既有执行器表达差<1e-12W。Riccati矩阵有限、正定，线性求解残差<2e-15；参考动力学残差<1.1e-14。已有零尾C/B等价审计作为继承证据，没有重复同一飞行。

| 组别 | 0.5ms任务通过 | 旧开环位置步长差 m | 新反馈位置步长差 m | 新姿态步长差 ° | 半步末1s最大位置误差 m | 最大驱动修正 rad/s | 本轮门槛通过 |
|---|---|---:|---:|---:|---:|---:|---|
{chr(10).join(rows)}

1ms运行同时检查零误差时原轨迹复现；0.5ms使用相同参考和增益，实际驱动随状态反馈变化。精度门槛仍为位置0.04m、姿态0.4°、角速度0.15rad/s，不把动作通过替代步长通过。完整原任务、准备、实际功率与驱动裁限检查见`runs/feedback_tracking_gate_v1/gate.json`。六条轨迹全部保存，不是成功率估计。

![实际Python轨迹：开环与反馈步长差，以及C恢复窗口的位置误差。](../figures/feedback_tracking.png)

## 有限扰动对照

{stress_text}

实际逐物理步跟踪误差、功率、电能、控制修正和限幅次数另见`runs/feedback_tracking_report_v1/metrics.json`与各批次轨迹。预检出现一次CasADi数值类型转换FutureWarning，检查通过；仅显式转为NumPy数组消除警告，并在后续运行前提前设置单线程环境变量，没有修改数学表达或再调增益。

## 本轮能说明什么

{decision} 它检验的是已知参考附近的反馈能力。C仍跟踪原C1候选，不是重新优化后的最佳尾桨方案；C性能优劣不能归因于构型本身。理想旋翼转速反馈、已知参数、小范围误差、固定尾向都是当前限制。

接下来按`algorithm_roadmap_2026-11-13.md`第二步，先检查相同功率与响应条件下的俯仰制动能力，再决定是否联合优化提前预转。C以B加零尾驱动为已知基线；C−B检验尾桨作用，C−A检验装机净收益。本轮没有启动这些后续优化。
'''
    (ROOT/'docs/feedback_tracking_report.md').write_text(text,encoding='utf-8',newline='\n')
    files=[Path(__file__),ROOT/'configs/feedback_tracking_plan.json',ROOT/'runs/feedback_tracking_gate_v1/gate.json',
        ROOT/'runs/offline_pitch_report_v1/derived_metrics.json',
        ROOT/'runs/offline_pitch_C1_v4/replay/control_states.npz',ROOT/'runs/offline_pitch_C_half_v1/replay/control_states.npz']
    for folder in [ROOT/'runs/feedback_tracking_preflight_v1']+[ROOT/f'runs/feedback_tracking_{v}_{label}_v1' for v in 'ABC' for label in ['1ms','half']]+[ROOT/f'runs/feedback_tracking_C_pulse_{m}_v1' for m in stress]:
        files += [p for p in folder.rglob('*') if p.is_file()]
    (out/'analysis_source.py').write_bytes(Path(__file__).read_bytes())
    write(out/'provenance.json',dict(input_hashes={str(p.relative_to(ROOT)):hashlib.sha256(p.read_bytes()).hexdigest() for p in files},
        output_hashes={str(p.relative_to(ROOT)):hashlib.sha256(p.read_bytes()).hexdigest() for p in [out/'metrics.json',ROOT/'docs/feedback_tracking_report.md',ROOT/'figures/feedback_tracking.png',ROOT/'figures/feedback_tracking.pdf']}))
    print(decision)


if __name__=='__main__':
    ap=argparse.ArgumentParser();ap.add_argument('stage',choices=['gate','report']);args=ap.parse_args()
    out=ROOT/f'runs/feedback_tracking_{args.stage}_v1';out.mkdir(exist_ok=False)
    (gate if args.stage=='gate' else report)(out)
