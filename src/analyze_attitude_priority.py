"""Saved-data audit and comparison of geometric attitude-priority allocation."""
import csv
import hashlib
import json

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from scipy.spatial.transform import Rotation

from attitude_priority import ROOT, read, write, load_plan, snapshot, reference
from single_axis_model import VectorPlant, direction


def load_case(path, plan):
    summary = read(path/'summary.json')
    samples = np.load(path/'trajectory.npz')['samples']
    t, x = samples[:, 0], samples[:, 1:]
    R = Rotation.from_quat(x[:, [7, 8, 9, 6]]).as_matrix()
    tilt = np.rad2deg(np.arccos(np.clip(R[:, 2, 2], -1., 1.)))
    refs = np.array([reference(time, plan['task'])[0] for time in t])
    summary['path'] = path.relative_to(ROOT).as_posix()
    for name, lo, hi in [('accelerate', 2., 3.5), ('brake', 3.5, 5.)]:
        mask = (t >= lo-1e-10) & (t <= hi+1e-10)
        summary[f'{name}_peak_tilt_deg'] = float(tilt[mask].max())
    return summary, (t, x, tilt, np.linalg.norm(x[:, :3]-refs, axis=1))


def audit(path, plan):
    s = read(path/'summary.json')
    p = VectorPlant(plan, s['group'], s['slow'])
    states = np.load(path/'trajectory.npz')['samples']; x = states[:, 1:]
    records = np.load(path/'actuators.npz')['samples']
    dt = s['physics_dt_s']
    expected = records[:, 6:11]+(x[:-1, 13:18]-records[:, 6:11])*np.exp(-dt/p.taus)
    motor_error = float(np.max(np.abs(expected-x[1:, 13:18])))
    replay_error = 0.
    for time in [2.5, 3.8, 6.5]:
        i = min(round(time/dt), len(records)-1)
        new, _ = p.raw_step(x[i], records[i, 6:11], records[i, 11], dt)
        replay_error = max(replay_error, float(np.max(np.abs(new-x[i+1]))))
    force_error, log_error = 0., 0.
    for row in read(path/'controls.json'):
        state = x[round(row['time_s']/dt)]
        rp, rv, ra = reference(row['time_s'], plan['task'])
        cfg = plan['controller']
        acceleration = ra+cfg['position_gain']*(rp-state[:3])+cfg['velocity_gain']*(rv-state[3:6])
        acceleration = np.clip(acceleration, -cfg['acceleration_limit_mps2'], cfg['acceleration_limit_mps2'])
        force = p.mass*(acceleration+np.array([0., 0., p.g]))
        reconstruct = np.array(row['desired_rotation'])@(np.array([0., 0., row['geometric_main_N']])+
            row['tail_target_N']*direction(row['desired_angle_rad']))
        error = float(np.max(np.abs(reconstruct-force)))
        force_error = max(force_error, error)
        log_error = max(log_error, abs(error-row['reconstruction_error_N']))
    E = np.diff(x[:, 20])
    checks = dict(clock=bool(len(states) == round(plan['task']['end_s']/dt)+1 and
                              np.max(np.abs(np.diff(states[:, 0])-dt)) < 1e-12),
        finite=bool(np.isfinite(states).all() and np.isfinite(records).all()),
        quaternion=bool(np.max(np.abs(np.linalg.norm(x[:, 6:10], axis=1)-1)) < 1e-12),
        exact_motors=motor_error < 1e-9, sampled_coupled_replay=replay_error < 1e-9,
        desired_pose_force=force_error < 1e-10,
        motor_bounds=bool(np.all(x[:, 13:18] >= -1e-9) and np.all(x[:, 13:18] <= p.wmax+1e-9)),
        main_thrust=bool(np.max(np.sum(p.kt[:4]*x[:, 13:17]**2, axis=1)) <= 20+1e-8),
        servo_bounds=bool(np.max(np.abs(x[:, 18])) <= np.deg2rad(p.servo['angle_limit_deg'])+1e-8 and
                          np.max(np.abs(x[:, 19])) <= np.deg2rad(p.servo['no_load_degps'])+1e-8),
        power=bool(records[:, 12].max() <= 300+1e-6),
        energy=bool(np.all(E >= -1e-9) and np.all(E <= records[:, 12]*dt+1e-8)),
        servo_energy=bool(abs(records[:, 17].sum()-s['servo_energy_J']) < 1e-8),
        shutdown=bool(x[-1, 17] < .1))
    return dict(passed=all(checks.values()), checks=checks, motor_error=motor_error,
                sampled_state_error=replay_error, force_error_N=force_error, force_log_error_N=log_error)


def main():
    plan = load_plan(); base = ROOT/'runs/attitude_priority_v1'
    assert read(base/'manifest.json')['status'] == 'completed'
    out = ROOT/'runs/attitude_priority_analysis_v1'; out.mkdir(exist_ok=False)
    snapshot(out, plan)
    first_paths = dict(A=ROOT/'runs/single_axis_dynamic_v2/A_1ms',
        B=ROOT/'runs/single_axis_dynamic_v2/B_1ms', L=base/'L_1ms', C=base/'C_1ms', C_slow=base/'C_slow_1ms')
    first, traces = {}, {}
    for key, path in first_paths.items():
        first[key], traces[key] = load_case(path, plan)
    selected = {}
    for key in first_paths:
        if key in 'AB':
            path = ROOT/f'runs/single_axis_refinement_v1/{key}_0p5ms'
        else:
            path = base/f'{key}_0p5ms'
            if not path.exists():
                path = first_paths[key]
        selected[key] = load_case(path, plan)[0]
    old = {key: read(ROOT/f'runs/single_axis_dynamic_v2/{key}_1ms/summary.json') for key in ['L', 'C', 'C_slow']}
    paths = [base/s['case'] for s in read(base/'summaries.json')]
    audits = {path.name: audit(path, plan) for path in paths}
    selected_pass = {key: val for key, val in selected.items() if val['task_passed']}
    comparisons = {}
    if 'C' in selected_pass:
        c = selected_pass['C']
        for key in ['A', 'B', 'L']:
            if key in selected_pass:
                ref = selected_pass[key]
                comparisons[f'C_vs_{key}'] = dict(tilt_reduction_percent=100*(1-c['peak_tilt_deg']/ref['peak_tilt_deg']),
                    energy_increase_percent=100*(c['electrical_energy_J']/ref['electrical_energy_J']-1),
                    max_position_error_change_m=c['max_position_error_m']-ref['max_position_error_m'])
    refinements = read(base/'refinement.json')
    result = dict(selected=selected, first=first, old_control_1ms=old, audits=audits,
        comparisons=comparisons, refinement=refinements, new_physical_flights=read(base/'manifest.json')['new_physical_flights'],
        reuse='A/B references and prior numerical/physical checks reused; control explicitly delegates to unchanged legacy code',
        qualification='One task and nominal assumed model; slower case retained even if failed. Geometric priority does not model finite-time tail reachability.')
    write(out/'results.json', result)
    columns = ['case', 'task_passed', 'near_level_passed', 'physics_dt_s', 'peak_tilt_deg',
        'accelerate_peak_tilt_deg', 'brake_peak_tilt_deg', 'max_position_error_m', 'final_position_error_m',
        'final_speed_mps', 'electrical_energy_J', 'peak_power_W', 'alpha_min_deg', 'alpha_max_deg', 'peak_alpha_rate_degps']
    with (out/'comparison.csv').open('w', encoding='utf-8', newline='') as f:
        writer = csv.DictWriter(f, fieldnames=columns, extrasaction='ignore'); writer.writeheader()
        for key, value in selected.items():
            writer.writerow(dict(value, case=key))
    inputs = {path/f for path in paths+list(first_paths.values()) for f in ['trajectory.npz', 'summary.json', 'actuators.npz']}
    inputs |= {ROOT/v['path']/f for v in selected.values() for f in ['trajectory.npz', 'summary.json']}
    write(out/'data_hashes.json', {p.relative_to(ROOT).as_posix(): hashlib.sha256(p.read_bytes()).hexdigest() for p in sorted(inputs)})
    plt.rcParams.update({'font.family': 'DejaVu Sans', 'font.size': 10, 'axes.spines.top': False,
                         'axes.spines.right': False, 'pdf.fonttype': 42})
    fig, axes = plt.subplots(3, 2, figsize=(12, 10), layout='constrained')
    colors = dict(A='#0072B2', B='#666666', L='#CC79A7', C='#009E73', C_slow='#D55E00')
    styles = dict(A='-', B='--', L=':', C='-', C_slow='--')
    labels = dict(A='A: original (reused)', B='B: tail off (reused)', L='L: fixed +90', C='C: active tilt', C_slow='C: slow servo')
    kt = VectorPlant(plan, 'C').kt[4]
    for key, (t, x, tilt, error) in traces.items():
        label = labels[key]+(' [FAIL]' if not first[key]['task_passed'] else '')
        values = [x[:, 0], error, tilt, np.rad2deg(x[:, 18]), kt*x[:, 17]**2*np.sin(x[:, 18]), x[:, 20]]
        for ax, value in zip(axes.flat, values):
            ax.plot(t, value, color=colors[key], ls=styles[key], lw=1.5, label=label)
    tt = traces['A'][0]
    axes[0, 0].plot(tt, [reference(t, plan['task'])[0][0] for t in tt], 'k--', lw=1, label='Reference')
    axes[0, 1].axhline(.2, color='black', ls='--', lw=1)
    axes[1, 0].axhline(5, color='black', ls='--', lw=1)
    for ax, title, ylabel in zip(axes.flat,
        ['Forward motion', 'Position tracking error', 'Body tilt (5 deg property)', 'Actual tail angle', 'Actual body-x tail force', 'Whole-run electrical energy'],
        ['x (m)', 'Error (m)', 'Tilt (deg)', 'Angle (deg)', 'Force (N)', 'Energy (J)']):
        ax.set(title=title, xlabel='Python simulation time (s)', ylabel=ylabel, xlim=(0, 8))
        ax.axvspan(2, 3.5, color='#0072B2', alpha=.035)
        ax.axvspan(3.5, 5, color='#D55E00', alpha=.035)
        ax.grid(alpha=.2)
    handles, legends = axes[0, 0].get_legend_handles_labels()
    fig.legend(handles, legends, loc='outside lower center', ncol=3, fontsize=9)
    fig.suptitle('Attitude-priority allocation: same task and physical model\nSaved 1 ms trajectories; A/B reused; slow-servo failure retained', fontsize=13)
    fig.savefig(ROOT/'figures/attitude_priority.png', dpi=160)
    fig.savefig(ROOT/'figures/attitude_priority.pdf'); plt.close(fig)
    passed = all(a['passed'] for a in audits.values())
    write(out/'manifest.json', dict(status='completed' if passed else 'failed',
        semantics='Saved-data analysis only; no new physical flights, no synthetic animation'))
    print(json.dumps({'selected': selected, 'comparisons': comparisons,
                      'audits': audits, 'refinement': refinements}, indent=2))
    assert passed


if __name__ == '__main__':
    main()
