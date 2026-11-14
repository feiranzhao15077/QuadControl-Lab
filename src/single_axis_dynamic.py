"""Bounded model validation and first low-tilt translation comparison."""
import os
for key in ['OMP_NUM_THREADS', 'OPENBLAS_NUM_THREADS', 'MKL_NUM_THREADS']:
    os.environ[key] = '1'
import argparse
from copy import deepcopy
import hashlib
import json
from pathlib import Path
import subprocess
import shutil
import sys
import traceback
import zipfile

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

from single_axis_model import ROOT, REPO, VectorPlant, direction
from full_inversion_baseline import read, write
from core.state import QuadState
from core.dynamics import state_derivative
from core.state.quaternion import rotation_from_quaternion


def snapshot(out, plan):
    paths = {Path(__file__).resolve(), ROOT/'configs/single_axis_dynamic_plan.json',
             ROOT/plan['source']/'protocol.json', ROOT/plan['source']/'quad_params.yaml'}
    for module in list(sys.modules.values()):
        name = getattr(module, '__file__', None)
        if name:
            p = Path(name).resolve()
            if p.suffix == '.py' and (p.is_relative_to(REPO) or p.parent == ROOT/'src'):
                paths.add(p)
    hashes = {}
    with zipfile.ZipFile(out/'source_snapshot.zip', 'w', zipfile.ZIP_DEFLATED) as archive:
        for p in sorted(paths):
            rel = p.relative_to(ROOT).as_posix()
            archive.writestr(rel, p.read_bytes())
            hashes[rel] = hashlib.sha256(p.read_bytes()).hexdigest()
    write(out/'input_hashes.json', hashes)
    write(out/'plan.json', plan)


def normalized(x):
    x = x.copy()
    x[6:10] /= np.linalg.norm(x[6:10])
    return x


def preflight(plan, out):
    p = VectorPlant(plan, 'C')
    x = p.initial()
    x[10:13] = [.3, -.2, .1]
    x[17], x[18], x[19] = 1200., .2, .4
    driver = x[13:18].copy(); driver += [5, -5, 10, -10, 15]
    dx, diag = p.rhs(x, driver, .8, aero=False)
    eps = 1e-6
    plus, minus = normalized(x+eps*dx), normalized(x-eps*dx)
    hdot = (p.angular_momentum_world(plus)-p.angular_momentum_world(minus))/(2*eps)
    kdot = (p.kinetic(plus)-p.kinetic(minus))/(2*eps)
    energy_residual = abs(kdot-diag['mechanical_input_W']+diag['hinge_damping_W'])
    x[19] = 0.; driver = x[13:18].copy()
    initial_h, initial_k = p.angular_momentum_world(x), p.kinetic(x)
    work, rows, max_h = 0., [], 0.
    for step in range(401):
        rows.append(np.r_[step*.001, x, p.angular_momentum_world(x), p.kinetic(x), work])
        max_h = max(max_h, float(np.max(np.abs(p.angular_momentum_world(x)-initial_h))))
        if step == 400:
            break
        x, ds = p.raw_step(x, driver, .8, .001, aero=False)
        work += .001*sum(k*(d['mechanical_input_W']-d['hinge_damping_W']) for k, d in zip([1, 2, 2, 1], ds))/6
    integrated_energy_error = abs(p.kinetic(x)-initial_k-work)
    np.savez_compressed(out/'internal_torque_probe.npz', samples=np.array(rows),
                        semantics='torque-free angular subsystem, no aerodynamic forces; not a flight maneuver')
    # Fixed-axis limit: independently reconstruct the prior frozen-core RHS.
    fixed = VectorPlant(plan, 'L'); fixed.jperp = fixed.jparallel = 0.
    xf = fixed.initial(); xf[10:13] = [.2, -.3, .1]; xf[17] = 1000.
    uf = xf[13:18]+np.array([10, 0, -5, 15, -10])
    derivative, _ = fixed.rhs(xf, uf, np.pi/2)
    speed_dot = (uf-xf[13:18])/fixed.taus
    axes = np.zeros((5, 3)); axes[:4, 2] = fixed.main_spin; axes[4] = fixed.spin*direction(xf[18])
    H = (fixed.J*xf[13:18])@axes; Hd = (fixed.J*speed_dot)@axes
    thrust = fixed.kt*xf[13:18]**2
    wrench = fixed.main_matrix@thrust[:4]
    ft = thrust[4]*direction(xf[18])
    wrench += np.r_[ft, np.cross(fixed.r, ft)-fixed.spin*fixed.kappa*ft]
    state = QuadState.from_vector(xf[:13])
    expected = state_derivative(state=state, params=fixed.params, total_thrust_N=0.,
        torque_body_Nm=wrench[3:]-Hd-np.cross(xf[10:13], H),
        force_dist_world_N=state.rotation_wb@wrench[:3]).as_vector()
    fixed_error = float(np.max(np.abs(derivative[:13]-expected)))
    # Saved static +90deg sample must also be a trim in the locked dynamic model.
    static = read(ROOT/'runs/single_axis_authority_v1/results.json')['C_forward_sample']
    locked = VectorPlant(plan, 'L'); xt = locked.initial()
    xt[13:18] = static['required_motor_speeds_radps']
    trim, _ = locked.rhs(xt, xt[13:18], np.pi/2)
    trim_error = max(float(np.max(np.abs(trim[10:13]))), abs(trim[5]),
                     abs(trim[3]-static['horizontal_acceleration_mps2']))
    checks = dict(local_momentum=np.max(np.abs(hdot)) < 1e-7,
                  local_energy=energy_residual < 1e-6,
                  integrated_momentum=max_h < 1e-8,
                  integrated_energy=integrated_energy_error < 1e-7,
                  fixed_axis=fixed_error < 1e-10, saved_static=trim_error < 1e-10)
    result = dict(passed=bool(all(checks.values())), checks={k: bool(v) for k, v in checks.items()},
                  local_Hdot_error=float(np.max(np.abs(hdot))), local_energy_W=energy_residual,
                  integrated_H_error=max_h, integrated_energy_J=integrated_energy_error,
                  fixed_axis_rhs_error=fixed_error, saved_static_error=trim_error,
                  probe_final_alpha_deg=float(np.rad2deg(x[18])), probe_initial_alpha_deg=float(np.rad2deg(.2)))
    write(out/'verification.json', result)
    print(json.dumps(result), flush=True)
    if not result['passed']:
        raise RuntimeError('preflight physical validation failed; no flight runs permitted')


def smooth(u):
    s = np.clip(u, 0., 1.)
    return s**3*(10-15*s+6*s*s)


def reference(t, task):
    u = np.clip((t-task['start_s'])/task['move_duration_s'], 0., 1.)
    distance, duration = task['distance_m'], task['move_duration_s']
    position = np.array([distance*smooth(u), 0., task['altitude_m']])
    velocity = np.array([distance/duration*30*u*u*(1-u)**2, 0., 0.])
    acceleration = np.array([distance/duration**2*60*u*(1-u)*(1-2*u), 0., 0.])
    return position, velocity, acceleration


def vee(m):
    return np.array([m[2, 1], m[0, 2], m[1, 0]])


class Controller:
    def __init__(self, p):
        self.p = p
        self.last_R = np.eye(3)
        self.rate_ref = np.zeros(3)
        self.driver = p.initial()[13:18]

    def command(self, t, x):
        p, task, cfg = self.p, self.p.plan['task'], self.p.plan['controller']
        rp, rv, ra = reference(t, task)
        acceleration = ra+cfg['position_gain']*(rp-x[:3])+cfg['velocity_gain']*(rv-x[3:6])
        acceleration = np.clip(acceleration, -cfg['acceleration_limit_mps2'], cfg['acceleration_limit_mps2'])
        desired_force = p.mass*(acceleration+np.array([0., 0., p.g]))
        R = rotation_from_quaternion(x[6:10])
        fb = R.T@desired_force
        ramp = smooth((t-task['spinup_start_s'])/(task['spinup_end_s']-task['spinup_start_s']))
        ramp *= 1-smooth((t-task['spindown_start_s'])/(task['spindown_end_s']-task['spindown_start_s']))
        angle, tail = x[18], 0.
        if p.group == 'C':
            tail = task['tail_bias_N']*ramp
            angle = float(np.arcsin(np.clip(fb[0]/max(tail, 1e-9), -1., 1.))) if tail > 1e-8 else 0.
            angle = float(np.clip(angle, -np.deg2rad(p.servo['command_limit_deg']), np.deg2rad(p.servo['command_limit_deg'])))
        elif p.group == 'L':
            tail = float(np.clip(fb[0], 0., 4.*ramp))
        residual = desired_force-R@(tail*direction(angle))
        b3 = residual/np.linalg.norm(residual)
        b2 = np.cross(b3, [1., 0., 0.]); b2 /= np.linalg.norm(b2)
        desired_R = np.column_stack([np.cross(b2, b3), b2, b3])
        dt = task['control_dt_s']
        raw_rate = Rotation.from_matrix(self.last_R.T@desired_R).as_rotvec()/dt
        blend = 1-np.exp(-dt/cfg['reference_rate_filter_s'])
        self.rate_ref += blend*(raw_rate-self.rate_ref)
        self.last_R = desired_R
        error = .5*vee(desired_R.T@R-R.T@desired_R)
        rate_error = x[10:13]-R.T@desired_R@self.rate_ref
        desired_wdot = -cfg['attitude_gain']*error-cfg['rate_gain']*rate_error
        tail_driver = np.sqrt(tail/p.kt[4])
        decay = np.exp(-dt/2/p.taus)
        probe = x.copy()
        # Ten-ms midpoint motor prediction; hinge state frozen only in allocator.
        # The physical integrator below always advances the coupled hinge state.
        def residuals(main_units):
            driver = np.r_[main_units*1000., tail_driver]
            probe[13:18] = driver+(x[13:18]-driver)*decay
            wd, _, wrench, *_ = p.angular(probe, (driver-probe[13:18])/p.taus, angle)
            return np.r_[wrench[2]-fb[2], (wd-desired_wdot)*.05]
        result = least_squares(residuals, np.clip(self.driver[:4]/1000., 1e-9, p.wmax[:4]/1000.-1e-9),
            bounds=(np.zeros(4), p.wmax[:4]/1000.), max_nfev=cfg['allocation_max_nfev'],
            ftol=1e-9, xtol=1e-9, gtol=1e-9)
        self.driver = np.r_[result.x*1000., tail_driver]
        return self.driver.copy(), angle, dict(allocation_success=bool(result.success),
            allocation_residual=float(np.linalg.norm(result.fun)), nfev=int(result.nfev),
            tail_target_N=tail, desired_angle_rad=angle, reference=np.r_[rp, rv, ra])


def metrics(plan, states, controls, records, reason):
    task, accept = plan['task'], plan['acceptance']
    times, x = states[:, 0], states[:, 1:]
    refs = np.array([reference(t, task)[0] for t in times])
    errors = np.linalg.norm(x[:, :3]-refs, axis=1)
    rotations = Rotation.from_quat(x[:, [7, 8, 9, 6]]).as_matrix()
    tilt = np.rad2deg(np.arccos(np.clip(rotations[:, 2, 2], -1., 1.)))
    final = times >= task['end_s']-accept['last_window_s']-1e-10
    complete = bool(abs(times[-1]-task['end_s']) < 1e-9)
    m = dict(completed=complete, abort_reason=reason, duration_s=float(times[-1]),
        max_position_error_m=float(errors.max()), max_altitude_error_m=float(np.abs(x[:, 2]-task['altitude_m']).max()),
        peak_tilt_deg=float(tilt.max()), electrical_energy_J=float(x[-1, 20]),
        peak_tail_thrust_N=float(np.max(x[:, 17]**2)*VectorPlant(plan, 'C').kt[4]),
        alpha_min_deg=float(np.rad2deg(x[:, 18].min())), alpha_max_deg=float(np.rad2deg(x[:, 18].max())),
        peak_alpha_rate_degps=float(np.rad2deg(np.abs(x[:, 19]).max())),
        final_position_error_m=float(errors[final].max()) if final.any() else None,
        final_speed_mps=float(np.linalg.norm(x[final, 3:6], axis=1).max()) if final.any() else None,
        final_tilt_deg=float(tilt[final].max()) if final.any() else None,
        final_rate_radps=float(np.linalg.norm(x[final, 10:13], axis=1).max()) if final.any() else None,
        peak_power_W=max((r['power_peak_W'] for r in records), default=0.),
        servo_energy_J=sum(r['servo_energy_J'] for r in records),
        spin_coupling_energy_J=sum(r['coupling_energy_J'] for r in records),
        peak_servo_torque_Nm=max((r['torque_peak_Nm'] for r in records), default=0.),
        power_governor_steps=sum(r['fraction'] < 1-1e-8 for r in records),
        driver_clipped_steps=sum(r['clipped'] for r in records),
        allocation_failures=sum(not c['allocation_success'] for c in controls))
    checks = dict(complete=complete, ground=bool(x[:, 2].min()>0),
        path=m['max_position_error_m'] <= accept['max_position_error_m'],
        altitude=m['max_altitude_error_m'] <= accept['max_altitude_error_m'],
        attitude=m['peak_tilt_deg'] <= accept['common_max_tilt_deg'],
        power=m['peak_power_W'] <= plan['power']['common_cap_W']+1e-6)
    for key in ['final_position_error_m', 'final_speed_mps', 'final_tilt_deg', 'final_rate_radps']:
        checks[key] = m[key] is not None and m[key] <= accept[key]
    m['checks'] = {k: bool(v) for k, v in checks.items()}
    m['task_passed'] = bool(all(checks.values()))
    m['near_level_passed'] = m['task_passed'] and m['peak_tilt_deg'] <= accept['near_level_max_tilt_deg']
    return m


def flight(plan, out, group, dt, slow=False):
    out.mkdir(exist_ok=False)
    p = VectorPlant(plan, group, slow)
    c = Controller(p); x = p.initial()
    write(out/'vehicle.json', p.meta | dict(group=group, slow=slow, servo=p.servo,
        module_inertia=plan['module'], physics_dt_s=dt))
    rows, controls, records, actuator_rows = [np.r_[0., x]], [], [], []
    reason = None
    try:
        period = round(plan['task']['control_dt_s']/dt)
        for step in range(round(plan['task']['end_s']/dt)):
            t = step*dt
            if step % period == 0:
                driver, angle, log = c.command(t, x)
                controls.append(dict(time_s=t, **log))
            x, record = p.step(x, driver, angle, dt)
            records.append(record)
            rows.append(np.r_[(step+1)*dt, x])
            actuator_rows.append(np.r_[t, driver, record['driver'], angle, record['power_peak_W'],
                record['servo_peak_W'], record['torque_peak_Nm'], record['fraction'], int(record['clipped']),
                record['servo_energy_J'], record['coupling_energy_J']])
            if x[2] <= 0:
                raise RuntimeError('ground contact')
    except Exception as e:
        reason = str(e)
        (out/'error.txt').write_text(traceback.format_exc(), encoding='utf-8')
    states = np.array(rows)
    np.savez_compressed(out/'trajectory.npz', samples=states,
        columns=np.array(['time_s']+[f'p_{a}_m' for a in 'xyz']+[f'v_{a}_mps' for a in 'xyz']+
        [f'q_{a}' for a in 'wxyz']+[f'omega_{a}_radps' for a in 'xyz']+
        [f'motor_{i}_radps' for i in range(5)]+['alpha_rad', 'alpha_rate_radps', 'electrical_J']))
    np.savez_compressed(out/'actuators.npz', samples=np.array(actuator_rows),
        columns=np.array(['time_s']+[f'request_{i}_radps' for i in range(5)]+[f'executed_{i}_radps' for i in range(5)]+
        ['angle_command_rad', 'stage_peak_power_W', 'stage_peak_servo_W', 'stage_peak_servo_torque_Nm',
         'power_fraction', 'driver_clipped', 'servo_interval_J', 'spin_coupling_interval_J']))
    write(out/'controls.json', [{k: v.tolist() if isinstance(v, np.ndarray) else v for k, v in row.items()} for row in controls])
    result = metrics(plan, states, controls, records, reason)
    result.update(group=group, slow=slow, physics_dt_s=dt)
    write(out/'summary.json', result)
    print(json.dumps(result), flush=True)
    return result


def refinement(plan, out):
    results = {}
    for group in 'ABLC':
        full = np.load(out/f'{group}_1ms'/'trajectory.npz')['samples']
        half = np.load(out/f'{group}_0p5ms'/'trajectory.npz')['samples'][::2]
        q1, q2 = full[:, 7:11], half[:, 7:11]
        dots = np.abs(np.sum(q1*q2, axis=1))
        r = dict(position_m=float(np.linalg.norm(full[:, 1:4]-half[:, 1:4], axis=1).max()),
            attitude_deg=float(np.rad2deg(2*np.arccos(np.clip(dots, -1, 1))).max()),
            rate_radps=float(np.linalg.norm(full[:, 11:14]-half[:, 11:14], axis=1).max()),
            energy_relative=float(abs(full[-1, 21]-half[-1, 21])/half[-1, 21]))
        a = plan['acceptance']
        r['passed'] = all(r[k] <= a['dt_'+k] for k in r)
        results[group] = r
    write(out/'refinement.json', results)
    print(json.dumps({'refinement': results}), flush=True)


def main():
    parser = argparse.ArgumentParser(); parser.add_argument('mode', choices=['preflight', 'batch'])
    parser.add_argument('--out', required=True, type=Path)
    parser.add_argument('--reuse-A', type=Path, help='Recover already saved A flight after summary serialization failure; never rerun its physics')
    args = parser.parse_args()
    plan = read(ROOT/'configs/single_axis_dynamic_plan.json')
    out = args.out; out.mkdir(exist_ok=False)
    snapshot(out, plan)
    manifest = dict(status='running', python=sys.version, numpy=np.__version__, mode=args.mode,
        physics_commit=subprocess.check_output(['git', 'rev-parse', 'HEAD'], cwd=REPO, text=True).strip())
    write(out/'manifest.json', manifest)
    try:
        assert manifest['physics_commit'] == plan['frozen_commit']
        if args.mode == 'preflight':
            preflight(plan, out)
        else:
            assert read(ROOT/'runs/single_axis_dynamic_preflight_v1/verification.json')['passed']
            summaries = []
            for group in 'ABLC':
                if group == 'A' and args.reuse_A is not None:
                    source = args.reuse_A
                    old_hashes = read(source.parent/'input_hashes.json')
                    assert old_hashes['src/single_axis_model.py'] == hashlib.sha256((ROOT/'src/single_axis_model.py').read_bytes()).hexdigest()
                    assert read(source.parent/'plan.json') == plan
                    states = np.load(source/'trajectory.npz')['samples']
                    assert abs(states[-1, 0]-plan['task']['end_s']) < 1e-9
                    saved = np.load(source/'actuators.npz')
                    cols = list(saved['columns']); values = saved['samples']
                    mapping = dict(power_peak_W='stage_peak_power_W', servo_peak_W='stage_peak_servo_W',
                        torque_peak_Nm='stage_peak_servo_torque_Nm', fraction='power_fraction', clipped='driver_clipped',
                        servo_energy_J='servo_interval_J', coupling_energy_J='spin_coupling_interval_J')
                    records = [{key: (bool(row[cols.index(col)]) if key == 'clipped' else float(row[cols.index(col)]))
                                for key, col in mapping.items()} for row in values]
                    result = metrics(plan, states, read(source/'controls.json'), records, None)
                    result.update(group='A', slow=False, physics_dt_s=.001,
                                  reused_from=source.resolve().relative_to(ROOT).as_posix())
                    dest = out/'A_1ms'; dest.mkdir(exist_ok=False)
                    for name in ['trajectory.npz', 'actuators.npz', 'controls.json', 'vehicle.json']:
                        shutil.copy2(source/name, dest/name)
                    write(dest/'summary.json', result)
                    summaries.append(result)
                    print(json.dumps(result), flush=True)
                else:
                    summaries.append(flight(plan, out/f'{group}_1ms', group, .001))
                write(out/'summaries.json', summaries)
            summaries.append(flight(plan, out/'C_slow_1ms', 'C', .001, slow=True))
            write(out/'summaries.json', summaries)
            if all(s['task_passed'] for s in summaries[:4]):
                for group in 'ABLC':
                    summaries.append(flight(plan, out/f'{group}_0p5ms', group, .0005))
                    write(out/'summaries.json', summaries)
                if all(s['task_passed'] for s in summaries[5:]):
                    refinement(plan, out)
            manifest['flight_count'] = len(summaries)
            manifest['new_physical_flights'] = len(summaries)-(1 if args.reuse_A else 0)
        manifest['status'] = 'completed'
    except Exception:
        manifest['status'] = 'failed'
        (out/'error.txt').write_text(traceback.format_exc(), encoding='utf-8')
        raise
    finally:
        write(out/'manifest.json', manifest)


if __name__ == '__main__':
    main()
