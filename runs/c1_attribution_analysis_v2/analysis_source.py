"""Read-only stage attribution from the two saved C1 physical replays."""
import csv
import hashlib
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from offline_pitch_model import ROOT, read, write
from offline_pitch_run import trajectory_difference
from prespin_braking_model import reference
from prespin_braking_run import angle_deg
from core.params import ParamLoader


def main():
    batch = ROOT / 'runs/c1_attribution_v1'
    result = read(batch / 'result.json')
    assert result['half_passed'] and result['tailoff_executed']
    out = ROOT / 'runs/c1_attribution_analysis_v2'
    out.mkdir(exist_ok=False)
    params_path = ROOT / 'runs/focused_pitch_middle_v1/quad_params.yaml'
    gravity = ParamLoader().load(params_path).environment.gravity_mps2
    files = [Path(__file__), ROOT / 'configs/c1_attribution_plan.json', batch / 'result.json', params_path]
    records, events, phases = {}, [], []
    for mode in ['tail_on', 'tail_off']:
        folder = batch / mode
        f = np.load(folder / 'physics.npz')
        t, x = f['time_s'], f['states']
        q, _, _, pv = reference(t, .02, gravity)
        angles = angle_deg(x[:, 6:10], q)
        pre = t <= .3 + 1e-10
        brake = (t > .3 + 1e-10) & (t < .32 - 1e-10)
        hold = t >= .32 - 1e-10
        norm = np.linalg.norm(x[:, 10:13], axis=1)
        side = np.linalg.norm(x[:, [10, 12]], axis=1)
        prep_values = dict(position_m=np.linalg.norm(x[:, :3] - pv[:, :3], axis=1),
                           velocity_mps=np.linalg.norm(x[:, 3:6] - pv[:, 3:], axis=1),
                           attitude_deg=angles, rate_error_radps=np.linalg.norm(x[:, 10:13] - [0, 2, 0], axis=1))
        prep_limits = dict(position_m=.005, velocity_mps=.01, attitude_deg=.3, rate_error_radps=.02)
        summary = read(folder / 'summary.json')
        for key, values in prep_values.items():
            source_key = 'body_rate_radps' if key == 'rate_error_radps' else key
            assert abs(float(values[pre].max()) - summary['preparation'][source_key]) < 1e-10

        def event(phase, metric, values, mask, limit, lower=False, tolerance=1e-9, times=t):
            idx = np.flatnonzero(mask)
            bad = idx[values[idx] < limit - tolerance] if lower else idx[values[idx] > limit + tolerance]
            first = int(bad[0]) if len(bad) else None
            events.append(dict(mode=mode, phase=phase, metric=metric, limit=limit,
                               sense='minimum' if lower else 'maximum', tolerance=tolerance,
                               min_value=float(values[idx].min()), max_value=float(values[idx].max()),
                               first_violation_s=float(times[first]) if first is not None else None,
                               first_violation_value=float(values[first]) if first is not None else None,
                               last_violation_s=float(times[bad[-1]]) if len(bad) else None,
                               violating_samples=int(len(bad)), total_samples=int(len(idx))))

        for key, values in prep_values.items():
            event('preparation', key, values, pre, prep_limits[key])
        event('braking', 'pitch_lower_radps', x[:, 11], brake, -.02, lower=True)
        event('braking', 'pitch_upper_radps', x[:, 11], brake, 2.05)
        event('braking', 'side_rate_radps', side, brake, .05)
        event('hold', 'total_rate_radps', norm, hold, .05)
        event('hold', 'attitude_deg', angles, hold, np.rad2deg(.02), tolerance=1e-8)
        all_t = np.ones(len(t), dtype=bool)
        event('all', 'altitude_m', x[:, 2], all_t, 7.5, lower=True)
        event('all', 'horizontal_m', np.linalg.norm(x[:, :2], axis=1), all_t, .6)
        event('all', 'speed_mps', np.linalg.norm(x[:, 3:6], axis=1), all_t, 2.)
        actuator = np.load(folder / 'actuator_physics.npz')['samples']
        at = actuator[:, 0]
        power = actuator[:, 16:21].sum(axis=1)
        event('all', 'electric_W', power, np.ones(len(at), dtype=bool), 300., tolerance=1e-8, times=at)
        tail = np.load(folder / 'tail_physics.npz')['samples']
        for phase, mask, pm in [('preparation', pre, at < .3 - 1e-10),
                                ('braking', brake, (at >= .3 - 1e-10) & (at < .32 - 1e-10)),
                                ('hold', hold, at >= .32 - 1e-10)]:
            phases.append(dict(mode=mode, phase=phase, pitch_min_radps=float(x[mask, 11].min()),
                               pitch_max_radps=float(x[mask, 11].max()),
                               roll_max_abs_radps=float(np.abs(x[mask, 10]).max()),
                               yaw_max_abs_radps=float(np.abs(x[mask, 12]).max()),
                               side_rate_max_radps=float(side[mask].max()),
                               total_rate_max_radps=float(norm[mask].max()),
                               main_electric_J=float(actuator[pm, 16:20].sum() * .0005),
                               tail_electric_J=float(actuator[pm, 20].sum() * .0005),
                               total_electric_J=float(power[pm].sum() * .0005),
                               tail_force_peak_N=float(tail[pm, 2].max())))
        prep_ratio = np.vstack([prep_values[k] / prep_limits[k] for k in prep_limits]).max(axis=0)
        records[mode] = dict(t=t, x=x, angles=angles, norm=norm, side=side, prep_ratio=prep_ratio,
                             actuator=actuator, tail=tail, summary=summary)
        files += [folder / n for n in ['physics.npz', 'commands.npz', 'summary.json', 'conditions.json', 'actuator_physics.npz', 'tail_physics.npz']]
    a, b = records['tail_on'], records['tail_off']
    assert np.array_equal(a['t'], b['t'])
    equality = dict(actual_main_speed_max_difference_radps=float(np.abs(a['x'][:, 13:17] - b['x'][:, 13:17]).max()),
                    executed_main_driver_max_difference_radps=float(np.abs(a['actuator'][:, 6:10] - b['actuator'][:, 6:10]).max()),
                    main_electric_power_max_difference_W=float(np.abs(a['actuator'][:, 16:20] - b['actuator'][:, 16:20]).max()),
                    initial_body_main_max_difference=float(np.abs(a['x'][0, :17] - b['x'][0, :17]).max()))
    first = min((r for r in events if r['mode'] == 'tail_off' and r['first_violation_s'] is not None), key=lambda r: r['first_violation_s'])
    first_index = int(np.flatnonzero(np.isclose(a['t'], first['first_violation_s'], rtol=0, atol=1e-12))[0])
    phase_difference = {}
    for name, mask in [('preparation', a['t'] <= .3 + 1e-10), ('braking', (a['t'] >= .3 - 1e-10) & (a['t'] <= .32 + 1e-10)), ('hold', a['t'] >= .32 - 1e-10)]:
        phase_difference[name] = trajectory_difference(a['x'][mask, :17], b['x'][mask, :17])
    # Independent B1 remains a read-only capability reference, not a retuned ablation.
    bp = ROOT / 'runs/joint_preparation_B_half_v1/result.json'
    independent_b = read(bp)
    files.append(bp)
    derived = dict(first_tailoff_violation=first, fixed_main_identity=equality,
                   reference_gravity_mps2=gravity, preparation_summary_crosscheck_passed=True,
                   first_violation_rates=dict(time_s=first['first_violation_s'], on=a['x'][first_index, 10:13].tolist(), off=b['x'][first_index, 10:13].tolist()),
                   on_off_phase_state_difference=phase_difference,
                   control_time_numeric_difference=result['control_time_difference'],
                   common_1ms_numeric_difference=result['common_1ms_difference'],
                   on_summary=a['summary'], off_summary=b['summary'], phase_accounting=phases,
                   total_on_minus_off_electric_J=a['summary']['model_electric_energy_J'] - b['summary']['model_electric_energy_J'],
                   independent_B_half_passed=independent_b['passed'],
                   independent_B_hold_rate_radps=independent_b['summary']['hold']['max_total_rate_radps'],
                   interpretation='Whole-sequence tail dependence; first failure during preparation prevents braking-only causal attribution. B has a different valid zero-tail input. No extra capability or efficiency claim.',
                   new_physical_replays=0, optimizations=0)
    write(out / 'results.json', derived)
    for filename, rows in [('constraint_events.csv', events), ('phase_accounting.csv', phases)]:
        with (out / filename).open('w', encoding='utf-8-sig', newline='') as f:
            writer = csv.DictWriter(f, fieldnames=list(rows[0]))
            writer.writeheader()
            writer.writerows(rows)

    plt.rcParams.update({'font.size': 10, 'axes.spines.top': False, 'axes.spines.right': False})
    fig, axes = plt.subplots(2, 2, figsize=(13, 9.4), layout='constrained')
    colors = {'tail_on': '#0072B2', 'tail_off': '#D55E00'}
    for mode in records:
        r = records[mode]
        t = r['t']
        pre, hold = t <= .3 + 1e-10, t >= .32 - 1e-10
        label = 'C1 tail on' if mode == 'tail_on' else 'Same main commands, tail off'
        style = '-' if mode == 'tail_on' else '--'
        axes[0, 0].plot(t[pre], r['prep_ratio'][pre], style, color=colors[mode], label=label)
        axes[0, 1].plot(t[hold], r['norm'][hold], style, color=colors[mode], label=label)
        axes[1, 0].plot(t[hold], r['angles'][hold], style, color=colors[mode], label=label)
    axes[0, 0].axhline(1., color='black', linestyle=':', label='Public preparation limit')
    axes[0, 0].axvline(first['first_violation_s'], color='gray', linestyle=':')
    axes[0, 0].set(title='Preparation already diverges before braking', xlabel='Python time (s)', ylabel='Worst normalized preparation error', xlim=(0, .3))
    axes[0, 0].legend(fontsize=8)
    axes[0, 1].axhline(.05, color='black', linestyle=':', label='Public limit 0.05 rad/s')
    axes[0, 1].set(title='Complete attitude-hold interval', xlabel='Python time (s)', ylabel='Total body rate (rad/s)', xlim=(.32, .52))
    axes[0, 1].legend(fontsize=8)
    axes[1, 0].axhline(np.rad2deg(.02), color='black', linestyle=':', label='Public limit 0.02 rad')
    axes[1, 0].set(title='Held attitude error from the original target', xlabel='Python time (s)', ylabel='Quaternion attitude error (deg)', xlim=(.32, .52))
    axes[1, 0].legend(fontsize=8)
    axes[1, 1].plot(a['tail'][:, 0], a['tail'][:, 2], color=colors['tail_on'], label='C1 actual midpoint tail thrust')
    axes[1, 1].plot(b['tail'][:, 0], b['tail'][:, 2], '--', color=colors['tail_off'], label='Tail off')
    axes[1, 1].axvspan(.3, .32, color='gray', alpha=.15, label='20 ms brake interval')
    axes[1, 1].set(title='Tail use begins during actual preparation', xlabel='Python time (s)', ylabel='Tail thrust (N)', xlim=(0, .52), ylim=(0, .12))
    axes[1, 1].legend(fontsize=8)
    for ax in axes.flat:
        ax.grid(alpha=.2)
    fig.suptitle('Archived C1: half-step validation and fixed-main tail-off replay\n'
                 'Actual Python physics: 0.5 ms; no reoptimization; no braking-only or extra-capability claim', fontsize=13)
    for ext in ['png', 'pdf']:
        target = out / ('c1_attribution.' + ext)
        fig.savefig(target, dpi=180, facecolor='white')
        (ROOT / 'figures' / target.name).write_bytes(target.read_bytes())
    plt.close(fig)
    (out / 'analysis_source.py').write_bytes(Path(__file__).read_bytes())
    write(out / 'manifest.json', dict(status='completed', new_physical_replays=0,
          input_sha256={p.relative_to(ROOT).as_posix(): hashlib.sha256(p.read_bytes()).hexdigest() for p in sorted(set(files))},
          output_sha256={p.name: hashlib.sha256(p.read_bytes()).hexdigest() for p in out.iterdir() if p.is_file()}))
    print(derived['first_tailoff_violation'])
    print(equality)
    print('phase_energy', phases)


if __name__ == '__main__':
    main()
