"""Read-only audit, prediction ablation and figures from saved response flights."""
import csv
import hashlib
import json
import zipfile

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

from servo_response import ROOT, read, write, load_plan, snapshot, forecast_tail, reference
from single_axis_model import VectorPlant, direction
from analyze_attitude_priority import load_case


def audit(path):
    plan = read(path/'case_plan.json'); summary = read(path/'summary.json')
    plant = VectorPlant(plan, summary['group'], summary['slow'])
    samples = np.load(path/'trajectory.npz')['samples']; x = samples[:, 1:]
    records = np.load(path/'actuators.npz')['samples']
    controls = read(path/'controls.json'); dt = summary['physics_dt_s']
    expected = records[:, 6:11]+(x[:-1, 13:18]-records[:, 6:11])*np.exp(-dt/plant.taus)
    motor_error = float(np.max(np.abs(expected-x[1:, 13:18])))
    replay_error, predictor_error = 0., 0.
    for time in [2.5, 3.8, 6.5]:
        i = round(time/dt)
        new, _ = plant.raw_step(x[i], records[i, 6:11], records[i, 11], dt)
        replay_error = max(replay_error, float(np.max(np.abs(new-x[i+1]))))
        row = controls[round(time/plan['task']['control_dt_s'])]
        mid, end, _ = forecast_tail(plant, x[i], np.array(row['predictor_driver_request']),
                                    row['desired_angle_rad'], row['response_horizon_s'])
        predictor_error = max(predictor_error, float(np.max(np.abs(mid-row['predicted_mid_state']))),
                              float(np.max(np.abs(end-row['predicted_end_state']))))
    force_error, log_error = 0., 0.
    angle_errors, force_errors = [], []
    for row in controls:
        i = round(row['time_s']/dt); state = x[i]
        rp, rv, ra = reference(row['time_s'], plan['task'])
        cfg = plan['controller']
        acceleration = ra+cfg['position_gain']*(rp-state[:3])+cfg['velocity_gain']*(rv-state[3:6])
        acceleration = np.clip(acceleration, -cfg['acceleration_limit_mps2'], cfg['acceleration_limit_mps2'])
        force = plant.mass*(acceleration+np.array([0., 0., plant.g]))
        tail = row['predicted_tail_N']; angle = row['compensation_tail_angle_rad']
        reconstruct = np.array(row['desired_rotation'])@(np.array([0., 0., row['geometric_main_N']])+
                                                        tail*direction(angle))
        error = float(np.max(np.abs(reconstruct-force)))
        force_error = max(force_error, error)
        log_error = max(log_error, abs(error-row['reconstruction_error_N']))
        j = i+round(row['response_horizon_s']/dt)
        angle_errors.append(np.rad2deg(angle-x[j, 18]))
        force_errors.append(tail*np.sin(angle)-plant.kt[4]*x[j, 17]**2*np.sin(x[j, 18]))
    E = np.diff(x[:, 20])
    checks = dict(
        clock=bool(len(samples) == round(plan['task']['end_s']/dt)+1 and
                   np.max(np.abs(np.diff(samples[:, 0])-dt)) < 1e-12 and
                   np.max(np.abs(records[:, 0]-samples[:-1, 0])) < 1e-12),
        finite=bool(np.isfinite(samples).all() and np.isfinite(records).all()),
        quaternion=bool(np.max(np.abs(np.linalg.norm(x[:, 6:10], axis=1)-1)) < 1e-12),
        exact_motors=motor_error < 1e-9, sampled_coupled_replay=replay_error < 1e-9,
        sampled_predictor_replay=predictor_error < 1e-9, desired_pose_force=force_error < 1e-10,
        motor_bounds=bool(np.all(x[:, 13:18] >= -1e-9) and np.all(x[:, 13:18] <= plant.wmax+1e-9)),
        main_thrust=bool(np.max(np.sum(plant.kt[:4]*x[:, 13:17]**2, axis=1)) <= 20+1e-8),
        servo_bounds=bool(np.max(np.abs(x[:, 18])) <= np.deg2rad(plant.servo['angle_limit_deg'])+1e-8 and
                          np.max(np.abs(x[:, 19])) <= np.deg2rad(plant.servo['no_load_degps'])+1e-8),
        power=bool(records[:, 12].max() <= 300+1e-6),
        energy=bool(np.all(E >= -1e-9) and np.all(E <= records[:, 12]*dt+1e-8) and
                    abs(x[-1, 20]-summary['electrical_energy_J']) < 1e-8),
        servo_energy=bool(abs(records[:, 17].sum()-summary['servo_energy_J']) < 1e-8),
        shutdown=bool(x[-1, 17] < .1))
    return dict(passed=all(checks.values()), checks=checks, motor_error=motor_error,
        sampled_state_error=replay_error, sampled_predictor_error=predictor_error,
        force_error_N=force_error, force_log_error_N=log_error,
        prediction=dict(horizon_s=plan['response_horizon_s'],
            angle_max_abs_error_deg=float(np.max(np.abs(angle_errors))),
            angle_rms_error_deg=float(np.sqrt(np.mean(np.square(angle_errors)))),
            body_x_force_max_abs_error_N=float(np.max(np.abs(force_errors))),
            body_x_force_rms_error_N=float(np.sqrt(np.mean(np.square(force_errors)))),
            limited_steps=sum(row['prediction_limited_steps'] for row in controls),
            clipped_steps=sum(row['prediction_clipped_steps'] for row in controls),
            qualification='Held previous main inputs, not actual new inputs. H=0 errors are current-state identities, not forecasts.'))


def comparison(case, baseline):
    return dict(
        both_task_passed=case['task_passed'] and baseline['task_passed'],
        tilt_reduction_percent=100*(1-case['peak_tilt_deg']/baseline['peak_tilt_deg']),
        path_error_reduction_percent=100*(1-case['max_position_error_m']/baseline['max_position_error_m']),
        energy_change_percent=100*(case['electrical_energy_J']/baseline['electrical_energy_J']-1))


def main():
    plan = load_plan(); base = ROOT/'runs/servo_response_v2'
    assert read(base/'manifest.json')['status'] == 'completed'
    out = ROOT/'runs/servo_response_analysis_v1'; out.mkdir(exist_ok=False)
    snapshot(out, plan)
    config = ROOT/'configs/servo_response_plan.json'
    with zipfile.ZipFile(out/'source_snapshot.zip', 'a', zipfile.ZIP_DEFLATED) as z:
        z.write(config, config.relative_to(ROOT).as_posix())
    hashes = read(out/'input_hashes.json')
    hashes[config.relative_to(ROOT).as_posix()] = hashlib.sha256(config.read_bytes()).hexdigest()
    write(out/'input_hashes.json', hashes)
    names = ['L', 'C', 'C_slow', 'C_slow_current']
    selected, first, traces, inputs = {}, {}, {}, set()
    for name in ['A', 'B']+names:
        first_path = (ROOT/f'runs/single_axis_dynamic_v2/{name}_1ms' if name in 'AB'
                      else base/f'{name}_1ms')
        half_path = (ROOT/f'runs/single_axis_refinement_v1/{name}_0p5ms' if name in 'AB'
                     else base/f'{name}_0p5ms')
        first[name], traces[name] = load_case(first_path, plan)
        selected[name] = load_case(half_path if half_path.exists() else first_path, plan)[0]
        inputs.update([first_path, half_path if half_path.exists() else first_path])
    old = {}
    for name in ['L', 'C', 'C_slow']:
        path = ROOT/f'runs/attitude_priority_v1/{name}_1ms'
        old[name], traces['old_'+name] = load_case(path, plan)
        inputs.add(path)
    paths = [base/s['case'] for s in read(base/'summaries.json')]
    audits = {path.name: audit(path) for path in paths}
    comparisons = {f'C_vs_{name}': comparison(selected['C'], selected[name]) for name in ['A', 'B', 'L']}
    comparisons.update({f'{name}_vs_old_1ms': comparison(first[name], old[name]) for name in ['L', 'C', 'C_slow']})
    comparisons['slow_10ms_vs_current'] = comparison(selected['C_slow'], selected['C_slow_current'])
    refinements = read(base/'refinement.json')
    result = dict(selected=selected, first=first, prior_geometric_1ms=old, audits=audits,
        comparisons=comparisons, refinement=refinements, new_physical_flights=8,
        qualification='One task, exact state and matched plant/controller models. Benefits of compensation do not establish necessity of prediction or general superiority. Prior slow failure retained; no new full flights in analysis.')
    write(out/'results.json', result)
    columns = ['case', 'task_passed', 'near_level_passed', 'physics_dt_s', 'peak_tilt_deg',
        'accelerate_peak_tilt_deg', 'brake_peak_tilt_deg', 'max_position_error_m', 'final_position_error_m',
        'final_speed_mps', 'electrical_energy_J', 'peak_power_W', 'alpha_min_deg', 'alpha_max_deg', 'peak_alpha_rate_degps']
    with (out/'comparison.csv').open('w', encoding='utf-8', newline='') as f:
        writer = csv.DictWriter(f, fieldnames=columns, extrasaction='ignore'); writer.writeheader()
        for key, val in selected.items():
            writer.writerow(dict(val, case=key))
        for key, val in old.items():
            writer.writerow(dict(val, case='prior_'+key+'_1ms'))
    files = {p/name for p in inputs for name in ['summary.json', 'trajectory.npz']}
    files |= {p/name for p in paths for name in ['actuators.npz', 'controls.json', 'case_plan.json']}
    files |= {base/name for name in ['plan.json', 'preflight.json', 'refinement.json', 'manifest.json']}
    write(out/'data_hashes.json', {p.relative_to(ROOT).as_posix(): hashlib.sha256(p.read_bytes()).hexdigest() for p in sorted(files)})
    plt.rcParams.update({'font.family': 'DejaVu Sans', 'font.size': 10, 'axes.spines.top': False,
                         'axes.spines.right': False, 'pdf.fonttype': 42})
    fig, axes = plt.subplots(4, 2, figsize=(12, 12), layout='constrained')
    groups = [['A', 'L', 'C', 'old_C'], ['old_C_slow', 'C_slow', 'C_slow_current']]
    colors = dict(A='#0072B2', L='#CC79A7', C='#009E73', old_C='#777777',
                  old_C_slow='#D55E00', C_slow='#009E73', C_slow_current='#0072B2')
    styles = dict(A='-', L=':', C='-', old_C='--', old_C_slow='--', C_slow='-', C_slow_current=':')
    labels = dict(A='A original (reused)', L='L fixed tail, 10 ms', C='C active, 10 ms',
        old_C='C prior geometry (reused)', old_C_slow='Prior slow C [FAIL, reused]',
        C_slow='Slow C, 10 ms', C_slow_current='Slow C, current state')
    kt = VectorPlant(plan, 'C').kt[4]
    for col, keys in enumerate(groups):
        for key in keys:
            t, x, tilt, error = traces[key]
            for row, value in enumerate([error*100, tilt, np.rad2deg(x[:, 18]), kt*x[:, 17]**2*np.sin(x[:, 18])]):
                axes[row, col].plot(t, value, color=colors[key], ls=styles[key], lw=1.5, label=labels[key])
        axes[1, col].axhline(5, color='black', ls='--', lw=1, label='5 deg property')
        axes[0, col].legend(fontsize=8, loc='upper right')
    axes[0, 1].axhline(20, color='black', ls=':', lw=1)
    axes[0, 0].set_title('Nominal actuators: tracking / attitude tradeoff')
    axes[0, 1].set_title('Slow servo: recovery and prediction ablation')
    for row, ylabel in enumerate(['Position error (cm)', 'Body tilt (deg)', 'Actual tail angle (deg)', 'Actual tail body-x force (N)']):
        for col in range(2):
            ax = axes[row, col]
            ax.set(xlabel='Python simulation time (s)', ylabel=ylabel, xlim=(0, 8))
            ax.axvspan(2, 3.5, color='#0072B2', alpha=.035)
            ax.axvspan(3.5, 5, color='#D55E00', alpha=.035)
            ax.grid(alpha=.2)
    fig.suptitle('Finite-response compensation: saved 1 ms physical trajectories\nSame task / gains / hardware assumptions; internal predictions are not flight traces', fontsize=13)
    fig.savefig(ROOT/'figures/servo_response.png', dpi=160)
    fig.savefig(ROOT/'figures/servo_response.pdf'); plt.close(fig)
    passed = all(a['passed'] for a in audits.values()) and all(r['passed'] for r in refinements.values())
    write(out/'manifest.json', dict(status='completed' if passed else 'failed',
        semantics='Read-only saved-data audit; sampled predictor and single-step replay probes only, no new full flights',
        figure_hashes={name: hashlib.sha256((ROOT/'figures'/name).read_bytes()).hexdigest()
                       for name in ['servo_response.png', 'servo_response.pdf']}))
    print(json.dumps(dict(audits_passed=passed, comparisons=comparisons,
        prediction={k: a['prediction'] for k, a in audits.items() if k.endswith('_1ms')}), indent=2))
    assert passed


if __name__ == '__main__':
    main()
