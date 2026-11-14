"""Read-only extended-dwell comparison, preserving failed candidates and null windows."""
import csv
import hashlib
from pathlib import Path
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from longer_inversion_model import ROOT, PLAN, read, write


def main():
    batch = read(ROOT/'runs/longer_inversion_batch_v1/manifest.json')
    assert batch['status'] == 'completed'
    out = ROOT/'runs/longer_inversion_analysis_v1'; out.mkdir(exist_ok=False)
    legacy = read(ROOT/'runs/longer_inversion_preflight_v1/legacy_results.json')['runs']
    rows, events, files, candidates = [], [], [Path(__file__)], {}
    for job in batch['runs']:
        folder = ROOT/'runs'/job['run']
        r = read(folder/'result.json'); candidates[job['run']] = r
        row = {k:r[k] for k in ['vehicle','seed','return_status','solver_success','iterations','elapsed_s','rho',
                              'max_scaled_defect','max_hard_violation','max_nlp_violation',
                              'max_unrelaxed_task_violation','validated_candidate']}
        row['run'] = job['run']
        requested = np.load(folder/'full_commands.npz')['driver_radps']
        row['min_requested_driver_radps'] = float(requested.min())
        row['requested_driver_min_by_motor_radps'] = requested.min(axis=0).tolist()
        row['requested_driver_max_by_motor_radps'] = requested.max(axis=0).tolist()
        row['replay_performed'] = 'replay' in r
        if 'replay' in r:
            p = r['replay']; m = p['maxima']
            row.update(abort_reason=p['abort_reason'], task_passed=p['raw_passed'] and p['dense_passed'],
                       failed_dense_checks=[k for k,v in p['dense_checks'].items() if not v],
                       prep_passed=p['preparation_guard']['passed'],
                       tracking_deg=m['motion_attitude_deg'], inversion_deg=m['inverted_attitude_deg'],
                       inversion_rate_radps=m['inverted_rate_radps'], altitude_loss_m=m['altitude_loss_m'],
                       recovery_position_m=m['recovery_position_m'], recovery_speed_mps=m['recovery_speed_mps'],
                       energy_J=p['model_energy_J'], tail_peak_N=p['tail_peak_N'],
                       power_peak_W=p['power_peak_W'], governor_steps=p['power_governor_steps'],
                       clipping_steps=p['driver_clipped_steps'])
            events.extend(read(folder/'replay/dense_result.json')['events'])
            # An early abort makes the runner's full-command-coverage flag false.
            # Independently test commands on the actually executed prefix, so a
            # task failure is not mislabelled as an actuator-execution failure.
            midpoint = np.load(folder/'replay/midpoint_physics.npz')['samples']
            requested = np.load(folder/'full_commands.npz')['driver_radps']
            wanted = np.repeat(requested, 10, axis=0)[:len(midpoint)]
            row['executed_prefix_driver_error_radps'] = float(np.max(np.abs(midpoint[:,16:21]-wanted)))
            row['executed_prefix_driver_match'] = row['executed_prefix_driver_error_radps'] <= 1e-8
            row['physical_checks_excluding_duration'] = all(v for k,v in p['physical_checks'].items() if k != 'command_execution') and row['executed_prefix_driver_match']
        rows.append(row)
        files += [f for f in folder.rglob('*') if f.is_file()]
    selected = {}
    for v in 'ABC':
        options = [(name,r) for name,r in candidates.items() if r['vehicle'] == v and r['validated_candidate']]
        if v == 'C':
            options += [(name,r) for name,r in candidates.items() if r['vehicle'] == 'B' and r['validated_candidate']]
        if options:
            name, r = min(options, key=lambda item:(max(0.,item[1]['rho']), item[1]['departure']))
            selected[v] = dict(run=name, embedded_B=(v=='C' and r['vehicle']=='B'))
    result = dict(legacy=legacy, joint=rows, selected_for_half=selected,
                  solver_successes=sum(r['solver_success'] for r in rows),
                  valid_candidates=sum(r['validated_candidate'] for r in rows),
                  legacy_flights=3, joint_solves=len(rows), candidate_replays=sum(r['replay_performed'] for r in rows),
                  scope='One0.30s dwell point, not longest dwell or global infeasibility; all failures retained')
    write(out/'results.json', result)
    fields = list(dict.fromkeys(k for r in rows for k in r))
    with (out/'candidates.csv').open('w', newline='', encoding='utf-8') as f:
        w=csv.DictWriter(f,fieldnames=fields); w.writeheader(); w.writerows(rows)
    if events:
        with (out/'constraint_events.csv').open('w', newline='', encoding='utf-8') as f:
            w=csv.DictWriter(f,fieldnames=list(events[0]));w.writeheader();w.writerows(events)
    plot(rows, legacy)
    report(result)
    (out/'analysis_source.py').write_bytes(Path(__file__).read_bytes())
    files += [ROOT/'configs/longer_inversion_plan.json', ROOT/'runs/longer_inversion_preflight_v1/verification.json',
              ROOT/'runs/longer_inversion_preflight_v1/legacy_results.json', ROOT/'runs/longer_inversion_batch_v1/manifest.json']
    outputs = [p for p in out.iterdir() if p.is_file()] + [ROOT/'docs/longer_inversion_report.md', ROOT/'figures/longer_inversion.png', ROOT/'figures/longer_inversion.pdf']
    write(out/'manifest.json', dict(status='completed', input_sha256={p.relative_to(ROOT).as_posix():hashlib.sha256(p.read_bytes()).hexdigest() for p in files},
          output_sha256={p.relative_to(ROOT).as_posix():hashlib.sha256(p.read_bytes()).hexdigest() for p in outputs},
          plot_source='Actual saved1ms original Python flights, including failures and early stops; no invented or optimized-node trajectories'))
    print(__import__('json').dumps(result, indent=2), flush=True)


def plot(rows, legacy):
    plt.rcParams.update({'font.size':9, 'axes.spines.top':False, 'axes.spines.right':False, 'pdf.fonttype':42})
    fig, axes = plt.subplots(2, 3, figsize=(13, 7.4), constrained_layout=True)
    colors = ['#0072B2','#D55E00']
    for col, v in enumerate('ABC'):
        folder = ROOT/f'runs/longer_inversion_base_v1/longer_inversion_{v}_base'
        a = np.load(folder/'physics.npz')['samples']
        axes[0,col].plot(a[:,0],a[:,3],color='#666666',ls='--',label='Legacy controller: failed')
        for row in [r for r in rows if r['vehicle']==v and r['replay_performed']]:
            folder = ROOT/'runs'/row['run']/'replay'
            a=np.load(folder/'physics.npz')['samples'];s=read(folder/'summary.json')
            t=np.r_[a[:,0],s['simulated_duration_s']];x=np.vstack([a[:,1:14],s['final_state']])
            label=f"Joint seed {row['seed']}: {'valid' if row['validated_candidate'] else 'failed'}"
            axes[0,col].plot(t,x[:,2],color=colors[row['seed']],lw=1.25,label=label)
            q=x[:,6:10]/np.linalg.norm(x[:,6:10],axis=1)[:,None]
            err=np.rad2deg(2*np.arccos(np.clip(np.abs(q[:,2]),0,1)))
            mask=(t>=3.15-1e-9)&(t<=3.45+1e-9)
            axes[1,col].plot(t[mask],err[mask],color=colors[row['seed']],lw=1.25,label=label)
        if not any(r['vehicle']==v and r['replay_performed'] for r in rows):
            axes[1,col].text(.5,.35,'No admissible candidate inputs\n(no physical replay)',
                             transform=axes[1,col].transAxes,ha='center',va='center',fontsize=9)
        axes[0,col].axhline(3,color='black',ls=':',lw=1,label='5 m loss limit')
        axes[0,col].axhline(0,color='gray',lw=.7)
        axes[0,col].set(title=f'{v}: '+{'A':'original quad','B':'mechanism, tail off','C':'mechanism, tail enabled'}[v],
                        xlabel='Simulation time (s)',ylabel='Altitude (m)',xlim=(0,16.1))
        axes[0,col].legend(fontsize=7,loc='upper right')
        axes[1,col].axhline(8,color='black',ls=':',lw=1)
        axes[1,col].set(xlabel='Simulation time (s)',ylabel='Inverted attitude error (deg)',xlim=(3.15,3.45))
    for ax in axes.flat: ax.grid(alpha=.2)
    fig.suptitle('0.30 s inverted dwell | actual Python flight replays\n'
                 'Fixed 0.65 s flips; fixed tail direction; failed and aborted trajectories retained',fontsize=13)
    for ext in ['png','pdf']: fig.savefig(ROOT/f'figures/longer_inversion.{ext}',dpi=180)
    plt.close(fig)


def report(result):
    rows = result['joint']
    lines = ['# 0.30秒倒置：联合规划首轮结果', '', '2026-11-14。用户确认优先延长倒置时间。本轮保持两段翻转各0.65s，将倒置从0.15s延长到0.30s；准备与恢复要求、三组物理参数和公共验收不变。', '',
             f"完成3次旧策略完整飞行、{len(rows)}次等预算联合求解、{result['candidate_replays']}次候选原物理回放。正式收敛{result['solver_successes']}次，经原物理验收的有效候选{result['valid_candidates']}条。所有未收敛、非法驱动、任务失败和提前结束均保存。", '',
             '本轮是固定0.30s任务的可行性研究，不是最长倒置时间搜索。已有0.15s双步长成功基线继续有效；0.30s的失败不意味着最大能力恰好等于0.15s。', '',
             '## 旧控制策略的新任务结果', '',
             '| 构型 | 高度损失 m，门槛5 | 整个倒置最大姿态误差 ° | 整个倒置最大角速度 rad/s | 完整任务 |',
             '|---|---:|---:|---:|---|']
    for r in result['legacy']:
        m=r['maxima']; lines.append(f"| {r['vehicle']} | {m['altitude_loss_m']:.6f} | {m['inverted_attitude_deg']:.6f} | {m['inverted_rate_radps']:.6f} | {'通过' if r['passed'] else '失败'} |")
    lines += ['', '三组旧策略都违反高度预算，全部运行至最终时刻。翻到倒置和反向回正本身不是这轮的主要瓶颈；整段轨迹需要更好的推力与恢复安排。上述误差来自1ms密采样，含倒置区间边界。', '',
              '## 等预算联合求解', '',
              'A原机、B装机尾关闭、C装机尾工作各两个初值。每次最多180次迭代和180秒求解CPU时间，计时边界可能在一次迭代结束时略超出；建图/回放时间另计。未临时增加预算。第二初值对三组主桨加入同样比例扰动，C另有非零尾驱动初值；没有奖励尾桨使用。', '',
              '| 候选 | 求解状态 | 迭代 | 最大归一化动力学残差 | 最大硬约束违约 | 原物理结果 |', '|---|---|---:|---:|---:|---|']
    for r in rows:
        if not r['replay_performed']: status='驱动非法，拒绝回放'
        elif r['validated_candidate']: status='公共任务及预测一致性通过'
        elif r['abort_reason']=='ground_plane_reached': status='触地，任务失败'
        else: status='完成回放，验收失败'
        lines.append(f"| {r['vehicle']}{r['seed']} | {r['return_status']} | {r['iterations']} | {r['max_scaled_defect']:.6g} | {r['max_hard_violation']:.6g} | {status} |")
    if result['valid_candidates']==0:
        lines += ['', '**六个候选都没有形成经过原模型验收的可行轨迹，因此没有进入半步、关尾消融或更长倒置测试。** B也没有可行新解可供C嵌入；B→C零尾的模型等价性前置检查已经通过，但它不是一条成功轨迹。']
    else:
        lines += ['', '有效候选已按预定规则列入`selected_for_half`，仅通过原1ms验收尚不能宣称数值收敛；后续半步记录单独归档。']
    lines += ['', '优化节点满足某些姿态/恢复不等式，也不能抵消节点间动力学残差。当前未收敛候选不能用其节点轨迹作成功展示；图只画实际Python回放，拒绝回放的非法驱动没有伪造飞行曲线。负驱动没有被截为零再当成原解。', '',
              '提前触地的回放中，运行器的`command_execution`同时检查完整时域覆盖，因此会为假。独立分析另外核对实际执行前缀的驱动，明确区分提前结束与执行器不按指令执行；细节见候选CSV。真实功率保护或裁剪如有介入仍分别计数。', '',
              '未完成相同任务的候选不比较总耗能效率；提前触地导致较少的累计电能不能称为节能。未收敛候选之间也不据此进行尾桨性能排名。', '',
              '## 已完成的模型验证与局限', '',
              '新模型复用原三维刚体、四元数、精确电机响应、中点力矩和旋翼动量。对已保存0.15s完整原轨迹的符号复现、B/C零尾等价、新时序/最终窗口、方向导数与新基线动力学残差均通过；详见[方法与约束](longer_inversion_method.md)及[前置验证](../runs/longer_inversion_preflight_v1/verification.json)。没有用新物理替代原物理，也没有修改自主穿林代码。', '',
              'A/B问题约3.48万个变量、12.04万个约束，当前预算只允许有限迭代。前置检查时原轨迹已有高度硬约束违约，而当前松弛目标只覆盖姿态/倒置/恢复条件，没有覆盖高度预算。这是下一步需要检验的求解设计限制；本轮没有做修正后的对照，不能声称已经证明它是唯一原因。', '',
              '每10ms使用“各转子单步功率峰值之和≤299.5W”的光滑辅助变量包络，比原300W总功率条件保守。该限制也必须随数值方法一同报告，失败不能扩大为原物理问题的全局不可行证明。机构仍是固定180°单尾，参数未经实测，未测试空中转向或变形。', '',
              '## 下一步建议', '',
              '先修复完整动作的可行性求解，而不是继续堆叠倒置时长或扩大求解时间。应将高度预算与其他任务要求统一纳入可行性恢复，再逐步回到未放松的原约束；保留真实动力学、执行器与功率边界，始终以原物理回放为准。也可利用已通过0.15s轨迹做有限步长的时长延拓，减少一次延长到0.30s带来的初值失配。', '',
              '这些是待核验的方法调整，本轮尚未实施；下一轮应先声明有限预算并在原机上验证数值方法，成功后再给A/B/C相同资源。没有可靠可行轨迹前，不能回答新算法是否发挥尾桨作用，更不能用此轮失败否定原构想。', '',
              '## 归档', '',
              '独立分支`research/longer-inversion`；物理工作树保持`9488385`。旧策略数据在`runs/longer_inversion_base_v1`，六次求解在`runs/longer_inversion_A0_v1`等目录，原始求解器输出和退出状态在`runs/longer_inversion_batch_v1`。全部条件、源码快照、驱动、节点、真实状态、失败及功率账本保存。', '',
              '[完整JSON](../runs/longer_inversion_analysis_v1/results.json) · [候选CSV](../runs/longer_inversion_analysis_v1/candidates.csv) · [约束事件CSV](../runs/longer_inversion_analysis_v1/constraint_events.csv)', '',
              '![0.30s倒置任务的真实Python数据。旧策略和候选失败轨迹均保留；触地后曲线停止，非法驱动不生成飞行曲线。下排只显示实际倒置区间姿态误差，不代表整套动作成功。](../figures/longer_inversion.png)', '',
              '[矢量PDF](../figures/longer_inversion.pdf)。无示意动画、无实物验证。']
    (ROOT/'docs/longer_inversion_report.md').write_text('\n'.join(lines)+'\n',encoding='utf-8')


if __name__=='__main__': main()
