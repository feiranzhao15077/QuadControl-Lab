"""Read-only synthesis of the bounded joint-preparation experiments."""
import csv
import hashlib
import json
import re
from pathlib import Path
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
read = lambda p: json.loads(Path(p).read_text(encoding='utf-8'))
write = lambda p, x: Path(p).write_text(json.dumps(x, ensure_ascii=False, indent=2), encoding='utf-8')


def main():
    bp = ROOT / 'runs/joint_preparation_batch_v1/result.json'
    batch = read(bp)
    assert batch['status'] == 'completed' and len(batch['solves']) == 6
    out = ROOT / 'runs/joint_preparation_report_v1'
    out.mkdir(exist_ok=False)
    files = [Path(__file__), bp, ROOT / 'configs/joint_preparation_plan.json', ROOT / 'runs/joint_preparation_preflight_v1/verification.json']
    rows, records = [], {}
    for name in batch['solves'] + [batch['baseline']]:
        folder = ROOT / name
        r = read(folder / 'result.json')
        s = r.get('summary', {})
        console = ROOT / 'runs' / (folder.name + '.console.log')
        log = console.read_text(encoding='utf-8-sig')
        residual = lambda label: float(re.search('^' + label + r'.*$', log, re.M).group().split()[-1]) if re.search('^' + label + r'.*$', log, re.M) else None
        row = dict(run=folder.name, vehicle=r['vehicle'], seed=r['seed'], status=r['return_status'],
                   solver_success=r['solver_success'], iterations=r['iterations'], elapsed_s=r['elapsed_s'],
                   rho=r['rho'], actual_max_task_violation=r['actual_max_task_violation'],
                   max_hard_violation=r['max_hard_violation'], max_NLP_violation=r['max_NLP_violation'],
                   max_bound_violation=r['max_bound_violation'], unscaled_dual=residual('Dual infeasibility'),
                   unscaled_complementarity=residual('Complementarity'), public_candidate=r['public_candidate'],
                   prediction_pass=r.get('prediction_passed', False),
                   failed_checks=';'.join(k for k, v in s.get('checks', {}).items() if not v),
                   hold_rate_radps=s.get('hold', {}).get('max_total_rate_radps'),
                   hold_angle_deg=s.get('hold', {}).get('max_attitude_error_deg'),
                   peak_power_W=s.get('whole', {}).get('peak_model_electric_W'),
                   governor_steps=s.get('whole', {}).get('power_governor_steps'),
                   clipping_steps=s.get('whole', {}).get('driver_clipped_steps'),
                   prep_energy_J=s.get('phase_energy', {}).get('preparation_J'),
                   total_model_energy_J=s.get('model_electric_energy_J'),
                   entry_tail_N=s.get('brake_entry_tail_thrust_N'), tail_peak_N=s.get('tail_peak_midpoint_thrust_N'),
                   abort_reason=s.get('abort_reason'), selected=any(v['path'] == name for v in batch['selected'].values()))
        records[name] = r
        rows.append(row)
        files += [folder / 'result.json', folder / 'candidate.npz', console]
        files += [folder / 'replay' / n for n in ['physics.npz', 'commands.npz', 'conditions.json', 'tail_physics.npz', 'actuator_physics.npz'] if (folder / 'replay' / n).exists()]
    with (out / 'all_trials.csv').open('w', newline='', encoding='utf-8-sig') as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    selected, halves, entry = {}, {}, {}
    for v, choice in batch['selected'].items():
        r = records[choice['path']]
        selected[v] = r
        oldkey = {'A': 'A', 'B': 'B', 'C': 'C_prespun'}[v]
        oldpath = ROOT / f'runs/braking_feasibility_{oldkey}_5ms_lm_v1/result.json'
        old = read(oldpath)['summary']
        files.append(oldpath)
        new = r['summary']
        entry[v] = dict(previous_frozen_entry=old['brake_entry_state'], new_joint_entry=new['brake_entry_state'],
                        old_hold_rate_radps=old['hold']['max_total_rate_radps'], new_hold_rate_radps=new['hold']['max_total_rate_radps'],
                        old_prep_energy_J=old['phase_energy']['preparation_J'], new_prep_energy_J=new['phase_energy']['preparation_J'],
                        interpretation='C old/new states may use different local solutions; not a tail-only causal comparison.')
    for h in batch['half']:
        p = ROOT / h['path']
        halves[h['vehicle']] = read(p / 'result.json')
        files += [p / n for n in ['result.json', 'replay/physics.npz', 'replay/commands.npz']]
    ablation = read(ROOT / batch['tailoff']['path'] / 'result.json') if batch['tailoff'] else None
    if ablation:
        files += [ROOT / batch['tailoff']['path'] / n for n in ['result.json', 'replay/physics.npz', 'replay/commands.npz']]
    derived = dict(solves=6, baseline_replays=1, candidate_replays=sum('summary' in records[n] for n in batch['solves']),
                   solver_successes=sum(records[n]['solver_success'] for n in batch['solves']),
                   public_candidates=sum(records[n]['public_candidate'] for n in batch['solves']),
                   half_replays=len(halves), half_passes=sum(h['passed'] for h in halves.values()),
                   ablation_replays=int(ablation is not None), selected=batch['selected'], halves=halves,
                   entry_diagnostics=entry, ablation=ablation, trials=rows, new_replays_in_analysis=0)
    write(out / 'results.json', derived)

    plt.rcParams.update({'font.size': 10, 'axes.spines.top': False, 'axes.spines.right': False})
    fig, ax = plt.subplots(3, 2, figsize=(13.4, 12.2), layout='constrained')
    colors = {'A': '#0072B2', 'B': '#E69F00', 'C': '#009E73'}
    styles = {'A': '-', 'B': '--', 'C': '-.'}
    labels = []
    for i, row in enumerate(rows):
        label = row['vehicle'] + str(row['seed']) if row['iterations'] else 'C=B\nzero tail'
        labels.append(label)
        if row['hold_rate_radps'] is not None:
            ax[0, 0].bar(i, row['hold_rate_radps'], color=colors[row['vehicle']], edgecolor='#333333', linewidth=.5,
                         hatch='' if row['public_candidate'] else '//')
            ax[0, 0].text(i, row['hold_rate_radps'] * 1.05, f"{row['hold_rate_radps']:.3f}", ha='center', fontsize=8)
    ax[0, 0].axhline(.05, color='black', linestyle=':')
    ax[0, 0].set(xticks=range(len(rows)), xticklabels=labels, yscale='log', ylabel='Maximum held total rate (rad/s)',
                 title='Every candidate: hatched = task/prediction failed')
    ax[0, 0].set_ylim(bottom=.025, top=max(.075, max(r['hold_rate_radps'] or 0 for r in rows) * 1.5))
    for v, choice in batch['selected'].items():
        folder = ROOT / choice['path'] / 'replay'
        f = np.load(folder / 'physics.npz')
        t, x = f['time_s'], f['states']
        ax[0, 1].plot(t, x[:, 11], styles[v], color=colors[v], label=v)
        hold = t >= .32 - 1e-10
        ax[1, 0].plot(t[hold], np.linalg.norm(x[hold, 10:13], axis=1), styles[v], color=colors[v], label=v)
        a = np.load(folder / 'actuator_physics.npz')['samples']
        ax[2, 1].plot(a[:, 0], a[:, 16:21].sum(axis=1), styles[v], color=colors[v], label=v)
    ax[0, 1].axvspan(.3, .32, color='#BBBBBB', alpha=.3)
    ax[0, 1].axhspan(-.05, .05, xmin=.5, xmax=1, color='#BBBBBB', alpha=.2)
    ax[0, 1].set(xlim=(.28, .36), xlabel='Python time (s)', ylabel='Pitch rate (rad/s)', title='Selected candidates: braking and torque unloading')
    ax[0, 1].legend()
    ax[1, 0].axhline(.05, color='black', linestyle=':', label='Public limit')
    ax[1, 0].set(xlabel='Python time (s)', ylabel='Total body rate (rad/s)', title='Selected candidates: full finite attitude hold', ylim=(0, .06))
    ax[1, 0].legend()
    new_a = ROOT / batch['selected']['A']['path'] / 'replay/physics.npz'
    old_a = ROOT / 'runs/braking_feasibility_A_5ms_lm_v1/replay/physics.npz'
    files.append(old_a)
    for p, linestyle, prefix in [(old_a, '--', 'Fixed prep'), (new_a, '-', 'Joint prep')]:
        f = np.load(p)
        for ids, color, label in [([13, 14], '#0072B2', 'negative pitch pair'), ([15, 16], '#D55E00', 'positive pitch pair')]:
            ax[1, 1].plot(f['time_s'], f['states'][:, ids].mean(axis=1), linestyle, color=color, label=prefix + ': ' + label)
    ax[1, 1].axvline(.3, color='gray', linestyle=':')
    ax[1, 1].set(xlim=(.24, .35), xlabel='Python time (s)', ylabel='Actual pair-mean rotor speed (rad/s)', title='A example: actual motor preparation changes')
    ax[1, 1].legend(fontsize=8)
    cp = ROOT / batch['selected']['C']['path'] / 'replay/tail_physics.npz'
    tail = np.load(cp)['samples']
    ax[2, 0].plot(tail[:, 0], tail[:, 2], color=colors['C'], label='Selected C: actual midpoint thrust')
    ax[2, 0].axvspan(.3, .32, color='#BBBBBB', alpha=.3)
    ax[2, 0].set(xlabel='Python time (s)', ylabel='Tail thrust (N)', title='Tail use is measured, not rewarded by objective')
    ax[2, 0].legend(fontsize=8)
    ax[2, 1].axhline(300, color='black', linestyle=':', label='Public budget')
    ax[2, 1].set(xlabel='Python time (s)', ylabel='Model electrical input (W)', title='Whole preparation / braking / finite hold')
    ax[2, 1].legend(fontsize=8)
    for axes in ax.flat:
        axes.grid(alpha=.2)
        axes.set_axisbelow(True)
    fig.suptitle('Joint preparation and 20 ms braking — actual original Python simulations\n'
                 '5 ms commands / 1 ms physics; acceptance and half-step checks recorded separately', fontsize=14)
    for ext in ['png', 'pdf']:
        target = out / ('joint_preparation.' + ext)
        fig.savefig(target, dpi=175, facecolor='white')
        (ROOT / 'figures' / target.name).write_bytes(target.read_bytes())
    plt.close(fig)
    (out / 'analysis_source.py').write_bytes(Path(__file__).read_bytes())
    write(out / 'manifest.json', dict(status='completed', physical_replays=0,
          inputs={p.relative_to(ROOT).as_posix(): hashlib.sha256(p.read_bytes()).hexdigest() for p in sorted(set(files))},
          outputs={p.name: hashlib.sha256(p.read_bytes()).hexdigest() for p in out.iterdir() if p.is_file()}))
    print(json.dumps({k: derived[k] for k in ['solves', 'solver_successes', 'public_candidates', 'candidate_replays', 'half_replays', 'half_passes', 'ablation_replays']}))


if __name__ == '__main__':
    main()
