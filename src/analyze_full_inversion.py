"""Dense full-inversion acceptance and plots from saved Python flights only."""
import csv
import hashlib
import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

from full_inversion_baseline import ROOT, read, write, ParamLoader, phase_reference
from analyze_focused_pitch import audit
from analyze_robust_closed_loop import compare


def samples(path):
    with np.load(path) as data:
        return data['samples']


def dense_metrics(folder, plan, recorded_wrench_target=True):
    cfg, summary = read(folder / 'conditions.json'), read(folder / 'summary.json')
    a = samples(folder / 'physics.npz')
    # Physics log records interval starts; include the genuine integrated endpoint.
    t = np.r_[a[:, 0], summary['simulated_duration_s']]
    x = np.vstack([a[:, 1:14], summary['final_state']])
    refs = [phase_reference(float(time), cfg) for time in t]
    phase = np.array([r[0] for r in refs])
    theta, rate = np.array([[r[1], r[2]] for r in refs]).T
    q = x[:, 6:10] / np.linalg.norm(x[:, 6:10], axis=1)[:, None]
    qref = np.column_stack([np.cos(theta/2), np.zeros(len(t)), np.sin(theta/2), np.zeros(len(t))])
    tracking = np.rad2deg(2*np.arccos(np.clip(np.abs(np.sum(q*qref, axis=1)), 0, 1)))
    inverted = np.rad2deg(2*np.arccos(np.clip(np.abs(q[:, 2]), 0, 1)))
    upright = np.rad2deg(2*np.arccos(np.clip(np.abs(q[:, 0]), 0, 1)))
    qw, qx, qy, qz = q.T
    # Row y of R_wb equals world+y expressed in the body frame.
    axis_body = np.column_stack([2*(qx*qy+qw*qz), 1-2*(qx*qx+qz*qz), 2*(qy*qz-qw*qx)])
    rate_error = np.linalg.norm(x[:, 10:13]-axis_body*rate[:, None], axis=1)
    rate_norm = np.linalg.norm(x[:, 10:13], axis=1)
    world_pitch_rate = np.sum(x[:, 10:13]*axis_body, axis=1)
    angle = np.rad2deg(np.unwrap(2*np.arctan2(q[:, 2], q[:, 0])))
    start = cfg['prehover_s']+cfg['boost_s']
    segments = cfg['motion']['segments']
    inv_start = start+segments[0]['duration_s']
    inv_end = inv_start+segments[1]['duration_s']
    action_end = inv_end+segments[2]['duration_s']
    action = (t >= start-1e-10) & (t <= action_end+1e-10)
    dwell = (t >= inv_start-1e-10) & (t <= inv_end+1e-10)
    final = t >= cfg['duration_s']-cfg['acceptance']['final_window_s']-1e-10
    limits = plan['acceptance']
    target = np.array([0, 0, cfg['initial_altitude_m']])
    fields = {
        'motion_attitude_deg': (tracking, action, limits['tracking_error_deg']),
        'motion_rate_error_radps': (rate_error, action, limits['rate_error_radps']),
        'inverted_attitude_deg': (inverted, dwell, limits['inverted_attitude_error_deg']),
        'inverted_rate_radps': (rate_norm, dwell, limits['inverted_rate_radps']),
        'recovery_position_m': (np.linalg.norm(x[:, :3]-target, axis=1), final, limits['final_position_error_m']),
        'recovery_speed_mps': (np.linalg.norm(x[:, 3:6], axis=1), final, limits['final_speed_mps']),
        'recovery_attitude_deg': (upright, final, limits['final_attitude_error_deg']),
        'recovery_rate_radps': (rate_norm, final, limits['final_body_rate_radps']),
        'altitude_loss_m': (np.maximum(cfg['initial_altitude_m']-x[:, 2], 0), np.ones(len(t), bool), limits['max_altitude_loss_m'])}
    checks, maxima, events = {}, {}, []
    for name, (values, mask, limit) in fields.items():
        indices = np.flatnonzero(mask)
        maximum = float(values[indices].max()) if len(indices) else None
        maxima[name] = maximum
        checks[name] = maximum is not None and maximum <= limit
        bad = np.flatnonzero(mask & (values > limit))
        worst = indices[np.argmax(values[indices])] if len(indices) else None
        events.append(dict(id=summary['id'], criterion=name, limit=limit,
                           passed=checks[name], maximum=maximum,
                           maximum_time_s=float(t[worst]) if worst is not None else None,
                           first_violation_s=float(t[bad[0]]) if len(bad) else None,
                           first_violation_phase=str(phase[bad[0]]) if len(bad) else None))
    expected_dwell = round((inv_end-inv_start)/cfg['physics_dt_s'])+1
    expected_final = round(cfg['acceptance']['final_window_s']/cfg['physics_dt_s'])+1
    travel = float(np.abs(np.diff(np.r_[0., angle[action]])).sum())
    requested_travel = sum(abs(b-a) for a,b in zip([0]+[s['target_deg'] for s in segments[:-1]],
                                                [s['target_deg'] for s in segments]))
    checks.update(completed=summary['abort_reason'] is None and abs(t[-1]-cfg['duration_s']) < 1e-9,
                  full_inversion_coverage=int(dwell.sum()) == expected_dwell,
                  full_recovery_window=int(final.sum()) == expected_final,
                  angular_travel=abs(travel-requested_travel) <= limits['angular_travel_tolerance_deg'],
                  above_ground=bool(np.all(x[:, 2] > limits['ground_z_m'])))
    checks = {k: bool(v) for k, v in checks.items()}
    # Check independent quaternion/rate extraction against existing control logs.
    control = list(csv.DictReader((folder / 'control.csv').open(encoding='utf-8')))
    max_angle_difference, max_rate_difference = 0., 0.
    for r in control:
        if r['phase'] in ['hover', 'boost', 'recovery']:
            continue
        i = round(float(r['time_s'])/cfg['physics_dt_s'])
        max_angle_difference = max(max_angle_difference, abs(tracking[i]-float(r['attitude_tracking_error_deg'])))
        max_rate_difference = max(max_rate_difference, abs(rate_error[i]-float(r['rate_tracking_error_radps'])))
    audit_crosscheck = dict(angle_difference_deg=max_angle_difference, rate_difference_radps=max_rate_difference,
                           passed=bool(max_angle_difference < 1e-5 and max_rate_difference < 1e-10))
    e, tail = samples(folder / 'actuator_physics.npz'), samples(folder / 'tail_physics.npz')
    account = []
    boundaries = [0., cfg['prehover_s'], start, inv_start, inv_end, action_end, cfg['duration_s']]
    names = ['hover', 'boost', 'flip_to_inverted', 'inverted_dwell', 'flip_to_upright', 'recovery']
    for name, begin, end in zip(names, boundaries[:-1], boundaries[1:]):
        mask = (e[:, 0] >= begin-1e-10) & (e[:, 0] < end-1e-10)
        power = e[mask, 16:21]
        account.append(dict(id=summary['id'], phase=name, start_s=begin, end_s=end,
                            samples=int(mask.sum()), main_energy_J=float(power[:, :4].sum()*cfg['physics_dt_s']),
                            tail_energy_J=float(power[:, 4].sum()*cfg['physics_dt_s']),
                            peak_total_W=float(power.sum(axis=1).max()) if len(power) else None,
                            tail_impulse_Ns=float(tail[mask, 2].sum()*cfg['physics_dt_s'])))
    di = np.flatnonzero(dwell)
    dwell_details = dict(start_height_m=float(x[di[0], 2]), end_height_m=float(x[di[-1], 2]),
                         delta_height_m=float(x[di[-1], 2]-x[di[0], 2]),
                         start_vz_mps=float(x[di[0], 5]), end_vz_mps=float(x[di[-1], 5])) if len(di) else None
    row = dict(id=summary['id'], vehicle=cfg['vehicle'], physics_dt_s=cfg['physics_dt_s'],
               raw_passed=summary['passed'], dense_passed=all(checks.values()), dense_checks=checks,
               maxima=maxima, actual_axis_travel_deg=travel, inverted_flight=dwell_details,
               model_energy_J=summary['model_electric_energy_J'],
               tail_energy_J=float(e[:, 20].sum()*cfg['physics_dt_s']),
               tail_peak_N=float(tail[:, 2].max()), power_peak_W=float(e[:, 16:21].sum(axis=1).max()),
               power_governor_steps=summary['power_limited_steps'], driver_clipped_steps=summary['compensation_clipped_steps'],
               abort_reason=summary['abort_reason'])
    inverted_controls = [r for r in control if r['phase'] == 'inverted_dwell']
    requested_force = [float(r['collective_requested_N']) for r in inverted_controls] if recorded_wrench_target else []
    row['dwell_requested_body_Fz_N_range'] = [min(requested_force), max(requested_force)] if requested_force else None
    data = dict(t=t, x=x, phase=phase, ref_deg=np.rad2deg(theta), angle_deg=angle,
                ref_rate=rate, world_pitch_rate=world_pitch_rate, tracking_deg=tracking,
                power=e[:, 16:21].sum(axis=1), tail_N=tail[:, 2], sample_t=a[:, 0])
    return row, events, account, audit_crosscheck, data


def plot(data, out):
    plt.rcParams.update({'font.size': 9, 'axes.spines.top': False, 'axes.spines.right': False,
                         'pdf.fonttype': 42})
    fig, axes = plt.subplots(3, 2, figsize=(12, 9), constrained_layout=True)
    colors = {'A': '#0072B2', 'B': '#D55E00', 'C': '#009E73'}
    styles = {'A': '-', 'B': '--', 'C': '-.'}
    labels = {'A': 'A: original quad', 'B': 'B: mechanism, tail off', 'C': 'C: mechanism, tail on'}
    for vehicle in 'ABC':
        d = data[f'inverted_reverse_{vehicle}_half']
        style = dict(color=colors[vehicle], ls=styles[vehicle], lw=1.4, label=labels[vehicle])
        for ax, y in zip(axes[0], ['angle_deg', 'world_pitch_rate']):
            ax.plot(d['t'], d[y], **style)
        axes[1, 0].plot(d['t'], d['tracking_deg'], **style)
        axes[1, 1].plot(d['t'], d['x'][:, 2], **style)
        axes[2, 0].plot(d['sample_t'], d['power'], **style)
        axes[2, 1].plot(d['sample_t'], d['tail_N'], **style)
    ref = data['inverted_reverse_A_half']
    axes[0, 0].plot(ref['t'], ref['ref_deg'], ':', color='black', label='Requested')
    axes[0, 1].plot(ref['t'], ref['ref_rate'], ':', color='black', label='Requested')
    axes[1, 0].axhline(10, color='black', ls=':', lw=1)
    axes[1, 0].plot([3.15, 3.3], [8, 8], color='black', lw=2, label='Dwell limit 8 deg')
    axes[1, 1].axhline(8, color='black', ls=':', lw=1)
    axes[1, 1].axhline(3, color='gray', ls=':', lw=1, label='Altitude budget floor')
    axes[2, 0].axhline(300, color='black', ls=':', lw=1)
    labels_y = ['Pitch-axis projection (deg)', 'World-y angular rate (rad/s)',
                'Full attitude error (deg)', 'Altitude (m)',
                'Model propulsion input (W)', 'Actual tail thrust (N)']
    titles = ['A. Inversion and opposite-direction return', 'B. Braking and reversal',
              'C. Attitude tracking during action', 'D. Preparation, action and recovery',
              'E. Shared 300 W model ceiling', 'F. Tail use during action']
    for i, ax in enumerate(axes.flat):
        ax.set(xlabel='Simulation time (s)', ylabel=labels_y[i], title=titles[i])
        ax.grid(alpha=.2)
        ax.axvspan(3.15, 3.3, color='gray', alpha=.14)
        ax.set_xlim((0, 15.95) if i in [3, 4] else (2.45, 4.0))
    axes[0, 0].legend(loc='lower center', fontsize=8)
    fig.suptitle('Full inversion / reverse baseline | actual Python simulation, dt = 0.5 ms\n'
                 'Fixed tail direction; ideal-state feedback; no hardware validation', fontsize=13)
    for ext in ['png', 'pdf']:
        fig.savefig(ROOT / f'figures/full_inversion_baseline.{ext}', dpi=180)
    plt.close(fig)


def main():
    batch = ROOT / 'runs/full_inversion_baseline_v1'
    assert read(batch / 'manifest.json')['status'] == 'completed'
    out = ROOT / 'runs/full_inversion_analysis_v2'
    out.mkdir(exist_ok=False)
    p = read(batch / 'protocol.json')
    plan = p['study_plan']
    base = ParamLoader().load(batch / 'quad_params.yaml')
    rows, audits, events, accounts, data = [], [], [], [], {}
    files = [Path(__file__), ROOT / 'src/full_inversion_baseline.py', ROOT / 'src/analyze_focused_pitch.py',
             ROOT / 'src/analyze_robust_closed_loop.py', ROOT / 'configs/full_inversion_plan.json']
    for summary in read(batch / 'summary.json'):
        folder = batch / summary['id']
        audit_row, check = audit(folder, p, base)
        row, ev, account, crosscheck, d = dense_metrics(folder, plan)
        check['dense_control_crosscheck'] = crosscheck
        check['checks']['dense_control_crosscheck'] = crosscheck['passed']
        check['checks']['phase_energy_accounting'] = abs(sum(a['main_energy_J']+a['tail_energy_J'] for a in account)-row['model_energy_J']) < 1e-7
        row['physical_audit_passed'] = all(check['checks'].values())
        row['passed'] = row['raw_passed'] and row['dense_passed'] and row['physical_audit_passed']
        row['failed_solver_trials'] = audit_row['failed_solver_trials']
        row['selected_nonconverged'] = audit_row['nonconverged_selected']
        rows.append(row); audits.append(check); events.extend(ev); accounts.extend(account)
        data[row['id']] = d
    pairs = []
    for vehicle in 'ABC':
        left, right = [batch / f'inverted_reverse_{vehicle}_{b}' for b in ['base', 'half']]
        pair = compare(left, right)
        same = [r['passed'] for r in rows if r['vehicle'] == vehicle]
        # Original compare excludes final integrated endpoint; include it independently.
        x, y = read(left / 'summary.json')['final_state'], read(right / 'summary.json')['final_state']
        x, y = np.array(x), np.array(y)
        end = dict(position_m=float(np.linalg.norm(x[:3]-y[:3])),
                   attitude_deg=float(np.rad2deg(2*np.arccos(np.clip(abs(x[6:10]@y[6:10])/(np.linalg.norm(x[6:10])*np.linalg.norm(y[6:10])), 0, 1)))),
                   body_rate_radps=float(np.linalg.norm(x[10:13]-y[10:13])))
        pair.update(vehicle=vehicle, same_classification=same[0] == same[1], endpoint=end)
        pair['endpoint_within_limits'] = all(end[k] <= plan['acceptance'][lim] for k,lim in
                                              [('position_m','dt_position_m'), ('attitude_deg','dt_attitude_deg'), ('body_rate_radps','dt_rate_radps')])
        pairs.append(pair)
    gate = dict(physical_runs=len(rows), offline_trajectory_solves=0,
                all_audits_passed=all(r['physical_audit_passed'] for r in rows),
                all_task_passed=all(r['passed'] for r in rows),
                step_convergence_passed=all(p['within_old_diagnostic_limits'] and p['endpoint_within_limits'] and p['same_classification'] for p in pairs),
                policy='No extra physics runs or tuning in this stage')
    write(out / 'results.json', dict(gate=gate, runs=rows, step_pairs=pairs))
    write(out / 'validation.json', audits)
    for filename, table in [('constraint_events.csv', events), ('phase_accounting.csv', accounts)]:
        with (out / filename).open('w', newline='', encoding='utf-8') as f:
            writer = csv.DictWriter(f, fieldnames=list(table[0])); writer.writeheader(); writer.writerows(table)
    write(out / 'plot_semantics.json', dict(source='saved Python physics only', runs='all three half-step trajectories',
          pitch_projection='2 atan2(q_y,q_w), unwrapped; diagnostic, not Euler pitch; acceptance uses full quaternions',
          shaded_interval_s=[3.15, 3.3], model_power='per-step input ledger, not measured battery power'))
    plot(data, out)
    for f in files:
        (out / f.name).write_bytes(f.read_bytes())
    files += [f for f in batch.rglob('*') if f.is_file()]
    output_files = [f for f in out.iterdir() if f.is_file()] + [ROOT / f'figures/full_inversion_baseline.{e}' for e in ['png', 'pdf']]
    write(out / 'manifest.json', dict(status='completed', input_sha256={str(f.relative_to(ROOT)):hashlib.sha256(f.read_bytes()).hexdigest() for f in files},
          output_sha256={str(f.relative_to(ROOT)):hashlib.sha256(f.read_bytes()).hexdigest() for f in output_files}))
    print(json.dumps(dict(gate=gate, runs=rows, step_pairs=pairs), indent=2))


if __name__ == '__main__':
    main()
