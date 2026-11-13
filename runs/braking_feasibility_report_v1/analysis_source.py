"""Read saved diagnostics only; never optimize or advance the physical simulator."""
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
OUT = ROOT / 'runs/braking_feasibility_report_v1'
read = lambda p: json.loads(Path(p).read_text(encoding='utf-8'))
write = lambda p, x: Path(p).write_text(json.dumps(x, ensure_ascii=False, indent=2), encoding='utf-8')


def main():
    batch_path = ROOT / 'runs/braking_feasibility_batch_v2/result.json'
    batch = read(batch_path)
    assert batch['status'] == 'completed' and len(batch['solves']) == 8
    OUT.mkdir(exist_ok=False)
    files = [Path(__file__), batch_path, ROOT / 'configs/braking_feasibility_plan.json',
             ROOT / 'configs/braking_feasibility_solver_amendment.json']
    rows, actual = [], {}
    paths = [ROOT / 'runs/braking_feasibility_A_10ms_v1'] + [ROOT / r['path'] for r in batch['solves']]
    for folder in paths:
        r = read(folder / 'result.json')
        s = r['summary']
        f = np.load(folder / 'replay/physics.npz')
        t, x = f['time_s'], f['states']
        hold = np.flatnonzero(t >= .32 - 1e-10)
        rate = np.linalg.norm(x[:, 10:13], axis=1)
        peak = hold[np.argmax(rate[hold])]
        candidate = np.load(folder / 'candidate.npz')
        task = candidate['normalized_task_violations']
        group = ['brake_pitch_lower'] * 19 + ['brake_pitch_upper'] * 19 + ['brake_side_rate'] * 19 + ['held_rate'] * 201 + ['held_attitude'] * 201
        assert len(group) == len(task)
        # Summary consistency is a read-only data check, not another simulation.
        assert abs(rate[peak] - s['hold']['max_total_rate_radps']) < 1e-12
        console_path = ROOT / 'runs' / (folder.name + '.console.log')
        console = console_path.read_text(encoding='utf-8-sig')
        residual = lambda label: float(re.search('^' + label + r'.*$', console, re.M).group().split()[-1])
        row = dict(run=folder.name, key=r['key'], control_ms=r['control_ms'],
                   hessian=r.get('hessian_approximation', 'exact'), solver_status=r['return_status'],
                   iterations=r['iterations'], elapsed_s=r['elapsed_s'], rho=r['rho'],
                   actual_max_task_violation=max(0., float(task.max())), active_task_group=group[int(task.argmax())],
                   max_NLP_violation=r['max_constraint_violation'], max_bound_violation=r['max_bound_violation'],
                   unscaled_dual=residual('Dual infeasibility'), unscaled_complementarity=residual('Complementarity'),
                   task_pass=s['passed'], prediction_pass=r['prediction_passed'], public_candidate=r['public_candidate'],
                   failed_checks=';'.join(k for k, v in s['checks'].items() if not v),
                   hold_rate_radps=float(rate[peak]), hold_rate_peak_since_brake_ms=float((t[peak] - .3) * 1000),
                   hold_pitch_min_radps=float(x[hold, 11].min()), hold_pitch_max_radps=float(x[hold, 11].max()),
                   hold_attitude_deg=s['hold']['max_attitude_error_deg'],
                   peak_power_W=s['whole']['peak_model_electric_W'], governor_steps=s['whole']['power_governor_steps'],
                   clipped_steps=s['whole']['driver_clipped_steps'], tail_entry_N=s['brake_entry_tail_thrust_N'],
                   tail_peak_N=s['tail_peak_midpoint_thrust_N'], abort_reason=s['abort_reason'])
        rows.append(row)
        actual[(r['key'], r['control_ms'], row['hessian'])] = (t, x)
        files += [folder / n for n in ['result.json', 'candidate.npz', 'replay/physics.npz', 'replay/conditions.json', 'replay/commands.npz']]
        files.append(console_path)
    with (OUT / 'all_trials.csv').open('w', newline='', encoding='utf-8-sig') as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)

    budget_path = ROOT / 'runs/braking_feasibility_analytic_v1/results.json'
    budget = read(budget_path)['cases']
    files.append(budget_path)
    plan = read(ROOT / 'configs/braking_feasibility_plan.json')
    for source in plan['sources'].values():
        files += [ROOT / source / name for name in ['result.json', 'replay/commands.npz', 'replay/control_states.npz', 'replay/physics.npz']]
    derived = dict(actual_solves=len(rows), uniform_LM_solves=8,
                   solver_successes=sum(r['solver_status'] == 'Solve_Succeeded' for r in rows),
                   public_candidates=sum(r['public_candidate'] for r in rows), candidate_original_replays=9,
                   preflight_original_replays=1, half_replays=len(batch['half']), new_original_replays_in_analysis=0,
                   uniform_5ms_all_failed_only_held_rate=all(r['failed_checks'] == 'held_rate' for r in rows if r['control_ms'] == 5),
                   budgets=budget, trials=rows,
                   limits='Fixed entries, one local solve per grid/source; no global infeasibility or tail-effect attribution. No half-step claim for failed20ms trajectories.')
    write(OUT / 'results.json', derived)

    keys = list(plan['sources'])
    colors = dict(zip(keys, ['#0072B2', '#E69F00', '#009E73', '#CC79A7']))
    styles = dict(zip(keys, ['-', '--', ':', '-.']))
    labels = {'A': 'A: original', 'B': 'B: tail off', 'C_zero': 'C: near-zero entry', 'C_prespun': 'C: pre-spun entry'}
    plt.rcParams.update({'font.size': 10, 'axes.spines.top': False, 'axes.spines.right': False})
    fig, axes = plt.subplots(2, 2, figsize=(13.6, 9.4), layout='constrained')
    ax = axes[0, 0]
    ordered = rows[1:] + rows[:1]
    for i, r in enumerate(ordered):
        ax.bar(i, r['hold_rate_radps'], color=colors[r['key']] if r['hessian'] != 'exact' else '#888888',
               hatch='//' if r['control_ms'] == 10 else '', edgecolor='#333333', linewidth=.4)
        ax.text(i, r['hold_rate_radps'] * 1.06, f"{r['hold_rate_radps']:.3f}", ha='center', fontsize=8)
    ax.axhline(.05, color='black', linestyle=':', label='Public limit 0.05 rad/s')
    ax.set(yscale='log', ylim=(.035, 2.7), ylabel='Maximum held total rate (rad/s)',
           xticks=range(9), xticklabels=['A\n10', 'A\n5', 'B\n10', 'B\n5', 'C0\n10', 'C0\n5', 'Cp\n10', 'Cp\n5', 'A exact\n10'],
           xlabel='Source / command period (ms); hatched = 10 ms', title='All 9 candidate replays: none passes the task')
    ax.legend(fontsize=8)

    ax = axes[0, 1]
    for key in keys:
        t, x = actual[(key, 5, 'limited-memory')]
        use = t >= .32 - 1e-10
        ax.plot((t[use] - .3) * 1000, np.linalg.norm(x[use, 10:13], axis=1), styles[key], color=colors[key], label=labels[key])
    ax.axhline(.05, color='black', linestyle=':', label='Public limit')
    ax.set(xlim=(20, 220), ylim=(0, .12), xlabel='Time since braking begins (ms)', ylabel='Total body rate (rad/s)', title='5 ms commands: full finite attitude-hold interval')
    ax.legend(fontsize=8)

    ax = axes[1, 0]
    for key in keys:
        t, x = actual[(key, 5, 'limited-memory')]
        use = (t >= .315 - 1e-10) & (t <= .345 + 1e-10)
        ax.plot((t[use] - .3) * 1000, x[use, 11], styles[key], color=colors[key], label=labels[key])
    ax.axvline(20, color='#777777', linestyle='--')
    ax.axhspan(-.05, .05, xmin=1/6, xmax=1, color='#CCCCCC', alpha=.4)
    ax.set(xlim=(15, 45), xlabel='Time since braking begins (ms)', ylabel='Signed pitch rate (rad/s)', title='5 ms replay detail: residual rotation and reversal')
    ax.text(20.3, .35, 'Hold starts', fontsize=9)

    ax = axes[1, 1]
    index = np.arange(4)
    needed = [b['required_body_pitch_momentum_reduction_Nms'] for b in budget]
    optimistic = [b['optimistic_aerodynamic_braking_impulse_Nms'] for b in budget]
    ax.bar(index - .18, needed, width=.35, color='#777777', label='Required body pitch momentum reduction')
    ax.bar(index + .18, optimistic, width=.35, color='#AAAAAA', edgecolor='black', hatch='//', label='Relaxed aerodynamic impulse budget')
    ax.set(xticks=index, xticklabels=['A', 'B', 'C0', 'Cp'], ylabel='Angular impulse / momentum (N m s)',
           title='Analytical budget only: NOT feasible flight evidence', ylim=(0, .027))
    ax.legend(fontsize=8, loc='upper left')
    for ax in axes.flat:
        ax.grid(axis='y', alpha=.2)
        ax.set_axisbelow(True)
    fig.suptitle('20 ms braking from archived preparation states — simulation / conditional calculation\n'
                 'Original Python physics: 1 ms. Different entries prevent causal tail attribution.', fontsize=14)
    for ext in ['png', 'pdf']:
        target = OUT / ('braking_feasibility.' + ext)
        fig.savefig(target, dpi=180, facecolor='white')
        (ROOT / 'figures' / target.name).write_bytes(target.read_bytes())
    plt.close(fig)
    (OUT / 'analysis_source.py').write_bytes(Path(__file__).read_bytes())
    write(OUT / 'manifest.json', dict(status='completed', physical_replays=0,
          input_sha256={p.relative_to(ROOT).as_posix(): hashlib.sha256(p.read_bytes()).hexdigest() for p in sorted(set(files))},
          output_sha256={p.name: hashlib.sha256(p.read_bytes()).hexdigest() for p in OUT.iterdir() if p.is_file()}))
    print(json.dumps({k: v for k, v in derived.items() if k not in ['trials', 'budgets']}, ensure_ascii=False))


if __name__ == '__main__':
    main()
