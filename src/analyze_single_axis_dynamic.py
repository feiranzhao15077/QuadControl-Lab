"""Read-only audit and plots from saved physical trajectories, including failures."""
import csv
import hashlib
import sys
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from scipy.spatial.transform import Rotation

from single_axis_dynamic import ROOT, read, write, reference, snapshot
from single_axis_model import VectorPlant


def main():
    plan = read(ROOT/'configs/single_axis_dynamic_plan.json')
    base = ROOT/'runs/single_axis_dynamic_v2'
    refined = ROOT/'runs/single_axis_refinement_v1'
    assert read(base/'manifest.json')['status'] == read(refined/'manifest.json')['status'] == 'completed'
    out = ROOT/'runs/single_axis_dynamic_analysis_v1'; out.mkdir(exist_ok=False)
    snapshot(out, plan)
    paths = [base/f'{g}_1ms' for g in 'ABLC']+[base/'C_slow_1ms']+[refined/f'{g}_0p5ms' for g in 'ABC']
    audits, summaries, traces, hashes = {}, [], {}, {}
    for path in paths:
        summary = read(path/'summary.json')
        plant = VectorPlant(plan, summary['group'], summary['slow'])
        trajectory = np.load(path/'trajectory.npz')['samples']
        actuators = np.load(path/'actuators.npz')['samples']
        t, x = trajectory[:, 0], trajectory[:, 1:]
        dt = summary['physics_dt_s']
        expected = actuators[:, 6:11]+(x[:-1, 13:18]-actuators[:, 6:11])*np.exp(-dt/plant.taus)
        motor_error = float(np.max(np.abs(expected-x[1:, 13:18])))
        replay_error = 0.
        for i in np.unique(np.clip(np.array([0, .8, 2, 2.7, 3.5, 5, 6.5, 7.9])/dt, 0, len(actuators)-1).astype(int)):
            replay, ds = plant.raw_step(x[i], actuators[i, 6:11], actuators[i, 11], dt)
            replay_error = max(replay_error, float(np.max(np.abs(replay-x[i+1]))))
        energy_intervals = np.diff(x[:, 20])
        checks = dict(finite=bool(np.isfinite(trajectory).all() and np.isfinite(actuators).all()),
            full_time=bool(abs(t[-1]-plan['task']['end_s']) < 1e-9 and len(t) == round(t[-1]/dt)+1),
            clock=bool(np.max(np.abs(np.diff(t)-dt)) < 1e-12),
            normalized_attitude=bool(np.max(np.abs(np.linalg.norm(x[:, 6:10], axis=1)-1)) < 1e-12),
            motor_response=motor_error < 1e-9, sampled_body_hinge_replay=replay_error < 1e-9,
            speed_bounds=bool(np.all(x[:, 13:18]>=-1e-9) and np.all(x[:, 13:18]<=plant.wmax+1e-9)),
            main_actual_thrust=bool(np.max((plant.kt[:4]*x[:, 13:17]**2).sum(axis=1)) <= 20+1e-9),
            alpha_bound=bool(np.max(np.abs(x[:, 18])) <= np.deg2rad(plant.servo['angle_limit_deg'])+1e-9),
            alpha_speed_envelope=bool(np.max(np.abs(x[:, 19])) <= np.deg2rad(plant.servo['no_load_degps'])+1e-9),
            stage_power=bool(np.max(actuators[:, 12]) <= 300+1e-6),
            energy_ledger_envelope=bool(np.all(energy_intervals>=-1e-10) and np.all(energy_intervals<=actuators[:, 12]*dt+1e-9)),
            servo_energy=bool(abs(actuators[:, 17].sum()-summary['servo_energy_J']) < 1e-8),
            shutdown=bool(x[-1, 17] < .1))
        name = path.name
        audits[name] = dict(passed=all(checks.values()), checks=checks,
                           motor_error_radps=motor_error, sampled_state_error=replay_error)
        thrust = plant.kt[4]*x[:, 17]**2
        powered = (thrust >= 1.) & (t >= 2) & (t <= 5)
        summary['powered_action_alpha_min_deg'] = float(np.rad2deg(x[powered, 18].min())) if powered.any() else None
        summary['powered_action_alpha_max_deg'] = float(np.rad2deg(x[powered, 18].max())) if powered.any() else None
        summary['tail_Fx_min_N'] = float(np.min(thrust*np.sin(x[:, 18])))
        summary['tail_Fx_max_N'] = float(np.max(thrust*np.sin(x[:, 18])))
        summary['axis_turn_spin_momentum_peak_Nm'] = float(np.max(plant.J[4]*x[:, 17]*np.abs(x[:, 19])))
        summary['case'] = name
        summaries.append(summary); traces[name] = (t, x, actuators)
        for fname in ['trajectory.npz', 'actuators.npz', 'summary.json']:
            file = path/fname; hashes[file.relative_to(ROOT).as_posix()] = hashlib.sha256(file.read_bytes()).hexdigest()
    a, b, c = [next(s for s in summaries if s['case'] == f'{g}_0p5ms') for g in 'ABC']
    comparisons = dict(C_vs_A_tilt_reduction_percent=100*(1-c['peak_tilt_deg']/a['peak_tilt_deg']),
        C_vs_A_energy_increase_percent=100*(c['electrical_energy_J']/a['electrical_energy_J']-1),
        C_vs_B_energy_increase_percent=100*(c['electrical_energy_J']/b['electrical_energy_J']-1),
        qualification='Only this model, task and heuristic; L failed and was not refined; no global ability or energy advantage claim')
    write(out/'results.json', dict(audits=audits, summaries=summaries, comparisons=comparisons,
        refinement=read(refined/'results.json'), unique_flights=8,
        initial_failure='v1 A completed physically; NumPy boolean summary serialization failed; v2 reuses saved A data'))
    write(out/'data_hashes.json', hashes)
    columns = ['case', 'task_passed', 'near_level_passed', 'peak_tilt_deg', 'max_position_error_m',
               'max_altitude_error_m', 'final_position_error_m', 'final_speed_mps', 'electrical_energy_J',
               'peak_power_W', 'alpha_min_deg', 'alpha_max_deg', 'peak_alpha_rate_degps',
               'powered_action_alpha_min_deg', 'powered_action_alpha_max_deg', 'tail_Fx_min_N', 'tail_Fx_max_N',
               'servo_energy_J', 'axis_turn_spin_momentum_peak_Nm']
    with (out/'cases.csv').open('w', encoding='utf-8', newline='') as f:
        writer = csv.DictWriter(f, fieldnames=columns, extrasaction='ignore'); writer.writeheader(); writer.writerows(summaries)
    plt.rcParams.update({'font.family': 'DejaVu Sans', 'font.size': 10, 'axes.spines.top': False,
                         'axes.spines.right': False, 'pdf.fonttype': 42})
    fig, axes = plt.subplots(3, 2, figsize=(12, 10), layout='constrained')
    labels = {'A_1ms': 'A: original', 'B_1ms': 'B: tail off', 'L_1ms': 'L: fixed +90 (FAIL)',
              'C_1ms': 'C: active tilt (PASS)', 'C_slow_1ms': 'C: slow servo (FAIL)'}
    colors = ['#0072B2', '#666666', '#CC79A7', '#009E73', '#D55E00']
    styles = ['-', '--', ':', '-', '--']
    for name, color, style in zip(labels, colors, styles):
        t, x, actuator = traces[name]
        R = Rotation.from_quat(x[:, [7, 8, 9, 6]]).as_matrix()
        tilt = np.rad2deg(np.arccos(np.clip(R[:, 2, 2], -1, 1)))
        refs = np.array([reference(time, plan['task'])[0] for time in t])
        values = [x[:, 0], np.linalg.norm(x[:, :3]-refs, axis=1), tilt,
                  np.rad2deg(x[:, 18]), VectorPlant(plan, 'C').kt[4]*x[:, 17]**2*np.sin(x[:, 18]), x[:, 20]]
        for axis, value in zip(axes.flat, values):
            axis.plot(t, value, label=labels[name], color=color, ls=style, lw=1.5, alpha=.95)
    tt = traces['A_1ms'][0]
    axes[0, 0].plot(tt, [reference(t, plan['task'])[0][0] for t in tt], color='black', lw=1, ls='--', label='Reference')
    axes[0, 1].axhline(.2, color='black', ls='--', lw=1)
    axes[1, 0].axhline(5, color='black', ls='--', lw=1)
    for ax, title, ylabel in zip(axes.flat,
        ['Forward motion', 'Position tracking error', 'Body tilt (5 deg property)', 'Actual tail angle', 'Actual body-x tail force', 'Whole-run electrical energy'],
        ['x (m)', 'Error (m)', 'Tilt (deg)', 'Angle (deg)', 'Force (N)', 'Energy (J)']):
        ax.set(title=title, xlabel='Python simulation time (s)', ylabel=ylabel, xlim=(0, 8))
        ax.axvspan(2, 5, color='#999999', alpha=.08); ax.grid(alpha=.2)
    handles, legend = axes[0, 0].get_legend_handles_labels()
    fig.legend(handles, legend, loc='outside lower center', ncol=3, fontsize=9)
    fig.suptitle('Single-axis tail vectoring: first dynamic comparison\nAll curves: saved 1 ms physics; failures retained; assumed centered module / no drag', fontsize=13)
    fig.savefig(ROOT/'figures/single_axis_dynamic.png', dpi=160)
    fig.savefig(ROOT/'figures/single_axis_dynamic.pdf')
    plt.close(fig)
    write(out/'manifest.json', dict(status='completed' if all(a['passed'] for a in audits.values()) else 'failed',
        semantics='Read-only saved-data audit; plots contain all five first-batch cases, not animation; no new flights'))
    print(__import__('json').dumps({'audits': audits, 'comparisons': comparisons,
        'C_half': c}, indent=2))
    assert all(a['passed'] for a in audits.values())


if __name__ == '__main__':
    main()
