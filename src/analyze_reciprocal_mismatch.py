"""Audit and compare saved reciprocal flights, including unknown-servo forecasts."""
import csv
import hashlib
import json

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from scipy.spatial.transform import Rotation

from reciprocal_mismatch import ROOT, read, write, load_plan, archive, reference, controller_plant
from single_axis_model import VectorPlant, direction
from servo_response import forecast_tail


def load_case(path):
    plan = read(path/'case_plan.json'); summary = read(path/'summary.json')
    states = np.load(path/'trajectory.npz')['samples']; t, x = states[:, 0], states[:, 1:]
    R = Rotation.from_quat(x[:, [7, 8, 9, 6]]).as_matrix()
    tilt = np.rad2deg(np.arccos(np.clip(R[:, 2, 2], -1., 1.)))
    ref = np.array([reference(time, plan['task'])[0] for time in t])
    error = np.linalg.norm(x[:, :3]-ref, axis=1)
    summary['path'] = path.relative_to(ROOT).as_posix()
    for name, lo, hi in [('outbound', 2., 5.), ('inbound', 5.5, 8.5)]:
        mask = (t >= lo-1e-10) & (t <= hi+1e-10)
        summary[name+'_peak_tilt_deg'] = float(tilt[mask].max()) if mask.any() else None
        summary[name+'_max_position_error_m'] = float(error[mask].max()) if mask.any() else None
    return summary, (t, x, tilt, error, ref)


def audit(path):
    plan = read(path/'case_plan.json'); s = read(path/'summary.json')
    p = VectorPlant(plan, s['group'], s['slow']); model = controller_plant(plan, s['group'])
    states = np.load(path/'trajectory.npz')['samples']; x = states[:, 1:]
    records = np.load(path/'actuators.npz')['samples']; rows = read(path/'controls.json')
    dt = s['physics_dt_s']; count = len(records)
    exact = records[:, 6:11]+(x[:-1, 13:18]-records[:, 6:11])*np.exp(-dt/p.taus)
    motor_error = float(np.max(np.abs(exact-x[1:, 13:18])))
    actual_error, prediction_replay_error = 0., 0.
    for i in sorted(set(min(round(t/dt), count-1) for t in [2.5, 6.5, 10.8])):
        new, _ = p.raw_step(x[i], records[i, 6:11], records[i, 11], dt)
        actual_error = max(actual_error, float(np.max(np.abs(new-x[i+1]))))
    if s['group'] in ['L', 'C']:
        for ci in sorted(set(min(round(t/.01), len(rows)-1) for t in [2.5, 6.5, 10.8])):
            row = rows[ci]; i = round(row['time_s']/dt)
            mid, end, _ = forecast_tail(model, x[i], np.array(row['predictor_driver_request']),
                                        row['desired_angle_rad'], row['response_horizon_s'])
            prediction_replay_error = max(prediction_replay_error,
                float(np.max(np.abs(mid-row['predicted_mid_state']))), float(np.max(np.abs(end-row['predicted_end_state']))))
    force_error, angle_errors, force_errors = 0., [], []
    for row in rows if s['group'] in ['L', 'C'] else []:
        i = round(row['time_s']/dt); rp, rv, ra = reference(row['time_s'], plan['task'])
        cfg = plan['controller']
        acc = ra+cfg['position_gain']*(rp-x[i, :3])+cfg['velocity_gain']*(rv-x[i, 3:6])
        acc = np.clip(acc, -cfg['acceleration_limit_mps2'], cfg['acceleration_limit_mps2'])
        force = model.mass*(acc+np.array([0., 0., model.g]))
        tail, alpha = row['predicted_tail_N'], row['compensation_tail_angle_rad']
        reconstructed = np.array(row['desired_rotation'])@(np.array([0., 0., row['geometric_main_N']])+tail*direction(alpha))
        force_error = max(force_error, float(np.max(np.abs(force-reconstructed))))
        j = i+round(row['response_horizon_s']/dt)
        if j < len(x):
            angle_errors.append(np.rad2deg(alpha-x[j, 18]))
            force_errors.append(tail*np.sin(alpha)-p.kt[4]*x[j, 17]**2*np.sin(x[j, 18]))
    energy = np.diff(x[:, 20])
    checks = dict(clock=bool(len(states)==count+1 and np.max(np.abs(np.diff(states[:, 0])-dt))<1e-12 and
                            np.max(np.abs(records[:, 0]-states[:-1, 0]))<1e-12),
        finite=bool(np.isfinite(states).all() and np.isfinite(records).all()),
        quaternion=bool(np.max(np.abs(np.linalg.norm(x[:, 6:10], axis=1)-1))<1e-12),
        motors=motor_error<1e-9, sampled_physics=actual_error<1e-9,
        sampled_prediction=prediction_replay_error<1e-9, target_force=force_error<1e-10,
        motor_bounds=bool(np.all(x[:, 13:18]>=-1e-9) and np.all(x[:, 13:18]<=p.wmax+1e-9)),
        main_thrust=bool(np.max(np.sum(p.kt[:4]*x[:, 13:17]**2, axis=1))<=20+1e-8),
        hinge_bounds=bool(np.max(np.abs(x[:, 18]))<=np.deg2rad(p.servo['angle_limit_deg'])+1e-8 and
                          np.max(np.abs(x[:, 19]))<=np.deg2rad(p.servo['no_load_degps'])+1e-8),
        power=bool(records[:, 12].max()<=300+1e-6),
        energy=bool(np.all(energy>=-1e-9) and np.all(energy<=records[:, 12]*dt+1e-8) and
                    abs(x[-1, 20]-s['electrical_energy_J'])<1e-8),
        servo_ledger=bool(abs(records[:, 17].sum()-s['servo_energy_J'])<1e-8),
        summary_path=abs(load_case(path)[1][3].max()-s['max_position_error_m'])<1e-12)
    checks = {key:bool(value) for key,value in checks.items()}
    prediction = None
    if angle_errors:
        prediction = dict(horizon_s=plan['response_horizon_s'],
            max_angle_error_deg=float(np.max(np.abs(angle_errors))),
            rms_angle_error_deg=float(np.sqrt(np.mean(np.square(angle_errors)))),
            max_body_x_force_error_N=float(np.max(np.abs(force_errors))),
            rms_body_x_force_error_N=float(np.sqrt(np.mean(np.square(force_errors)))),
            forecast_limited_steps=sum(r['prediction_limited_steps'] for r in rows),
            forecast_clipped_steps=sum(r['prediction_clipped_steps'] for r in rows))
    return dict(passed=all(checks.values()), checks=checks, motor_error=motor_error,
        physical_replay_error=actual_error, predictor_replay_error=prediction_replay_error,
        force_error_N=force_error, prediction=prediction)


def main():
    plan = load_plan(); base = ROOT/'runs/reciprocal_mismatch_v1'
    assert read(base/'manifest.json')['status']=='completed'
    out = ROOT/'runs/reciprocal_mismatch_analysis_v1'; out.mkdir(exist_ok=False); archive(out, plan)
    names = [c['name'] for c in plan['reciprocal']['cases']]
    first, selected, traces = {}, {}, {}
    for name in names:
        first[name], traces[name] = load_case(base/(name+'_1ms'))
        half = base/(name+'_0p5ms')
        selected[name] = load_case(half)[0] if half.exists() else first[name]
    paths = [base/s['case'] for s in read(base/'summaries.json')]
    audits = {p.name: audit(p) for p in paths}
    refinement = read(base/'refinement.json')
    comparisons = {}
    for a, b in [('C', 'A'), ('C', 'B'), ('C', 'L'), ('C_slow_unknown', 'C_slow_known'),
                 ('C_slow_unknown', 'C_slow_current')]:
        s, r = selected[a], selected[b]
        comparisons[a+'_vs_'+b] = dict(both_passed=s['task_passed'] and r['task_passed'],
            tilt_change_deg=s['peak_tilt_deg']-r['peak_tilt_deg'],
            path_error_change_m=s['max_position_error_m']-r['max_position_error_m'],
            energy_change_percent=100*(s['electrical_energy_J']/r['electrical_energy_J']-1))
    write(out/'results.json', dict(selected=selected, first=first, audits=audits, refinement=refinement,
        comparisons=comparisons, new_physical_flights=len(paths),
        qualification='Exact state feedback, two fixed servo speed scenarios; not stochastic robustness or hardware evidence'))
    columns = ['case', 'task_passed', 'near_level_passed', 'physics_dt_s', 'peak_tilt_deg',
        'max_position_error_m', 'outbound_peak_tilt_deg', 'inbound_peak_tilt_deg',
        'outbound_max_position_error_m', 'inbound_max_position_error_m', 'electrical_energy_J', 'peak_power_W']
    with (out/'comparison.csv').open('w', encoding='utf-8', newline='') as f:
        writer = csv.DictWriter(f, fieldnames=columns, extrasaction='ignore'); writer.writeheader()
        for name, row in selected.items(): writer.writerow(dict(row, case=name))
    files = {p/f for p in paths for f in ['trajectory.npz', 'actuators.npz', 'controls.json', 'summary.json',
                                         'case_plan.json', 'controller_model.json']}
    files |= {base/f for f in ['plan.json', 'preflight.json', 'manifest.json', 'refinement.json']}
    write(out/'data_hashes.json', {p.relative_to(ROOT).as_posix(): hashlib.sha256(p.read_bytes()).hexdigest() for p in sorted(files)})
    plt.rcParams.update({'font.family':'DejaVu Sans', 'font.size':10, 'axes.spines.top':False,
                        'axes.spines.right':False, 'pdf.fonttype':42})
    fig, axes = plt.subplots(4, 2, figsize=(12, 12), layout='constrained')
    groups = [['A', 'B', 'L', 'C'], ['C_slow_known', 'C_slow_unknown', 'C_slow_current']]
    labels = ['A original', 'B tail off', 'L fixed +90', 'C active',
              'Slow C, known / 10 ms', 'Slow C, unknown / 10 ms', 'Slow C, unknown / current']
    colors = ['#0072B2', '#777777', '#CC79A7', '#009E73', '#009E73', '#D55E00', '#0072B2']
    styles = ['-', '--', ':', '-', '-', '--', ':']
    kt = VectorPlant(plan, 'C').kt[4]
    for col, group in enumerate(groups):
        for name in group:
            i = names.index(name); t, x, tilt, error, ref = traces[name]
            for row, value in enumerate([x[:, 0], error*100, tilt, kt*x[:, 17]**2*np.sin(x[:, 18])]):
                axes[row, col].plot(t, value, color=colors[i], ls=styles[i], lw=1.4,
                    label=labels[i]+(' [FAIL]' if not first[name]['task_passed'] else ''))
        axes[0, col].plot(t, ref[:, 0], 'k:', lw=1, label='Reference')
        axes[0, col].legend(fontsize=8)
        axes[2, col].axhline(5, color='black', ls=':', lw=1)
    axes[0, 0].set_title('Nominal model: same reciprocal task')
    axes[0, 1].set_title('Same slow plant: parameter knowledge / lookahead')
    for row, ylabel in enumerate(['Forward position (m)', 'Position error (cm)', 'Body tilt (deg)', 'Tail body-x force (N)']):
        for ax in axes[row]:
            ax.set(xlabel='Python simulation time (s)', ylabel=ylabel, xlim=(0, 11.5))
            ax.axvspan(2, 5, color='#0072B2', alpha=.04)
            ax.axvspan(5.5, 8.5, color='#D55E00', alpha=.04); ax.grid(alpha=.2)
    fig.suptitle('Reciprocal translation and servo mismatch\nSaved 1 ms physical trajectories; exact state feedback; no gain tuning', fontsize=13)
    fig.savefig(ROOT/'figures/reciprocal_mismatch.png', dpi=160)
    fig.savefig(ROOT/'figures/reciprocal_mismatch.pdf'); plt.close(fig)
    passed = all(a['passed'] for a in audits.values())
    write(out/'manifest.json', dict(status='completed' if passed else 'failed',
        semantics='Saved-data analysis and sampled step probes only; no new full flights',
        figure_hashes={n:hashlib.sha256((ROOT/'figures'/n).read_bytes()).hexdigest()
                       for n in ['reciprocal_mismatch.png', 'reciprocal_mismatch.pdf']}))
    print(json.dumps(dict(audits_passed=passed, comparisons=comparisons,
        selected={k:{f:v[f] for f in columns if f in v} for k,v in selected.items()},
        prediction={k:v['prediction'] for k,v in audits.items() if k.endswith('_1ms')}), indent=2))
    assert passed


if __name__=='__main__':
    main()
