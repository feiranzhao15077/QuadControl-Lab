"""Finite-response tail compensation with a bounded held-input predictor."""
import os
for key in ['OMP_NUM_THREADS', 'OPENBLAS_NUM_THREADS', 'MKL_NUM_THREADS']:
    os.environ[key] = '1'
from copy import deepcopy
import argparse
import hashlib
import json
import sys
import traceback
import zipfile

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

import single_axis_dynamic as legacy
from single_axis_dynamic import ROOT, read, write, reference, smooth, vee, snapshot
from attitude_priority import PriorityController, target_pose, compare_steps
from single_axis_model import VectorPlant, direction
from core.state.quaternion import rotation_from_quaternion


def load_plan():
    study = read(ROOT/'configs/servo_response_plan.json')
    plan = read(ROOT/study['base_plan'])
    plan.update(study_id=study['study_id'], budget=study['budget'], servo_response=study,
                response_horizon_s=study['horizon_s'])
    return plan


def known_tail_pose(force_world, thrust, angle):
    """Exact geometric target given a supplied (predicted or current) tail vector."""
    fx, fy, fz = np.asarray(force_world)
    if fz <= 0:
        raise ValueError('upright compensation requires positive desired vertical force')
    magnitude = float(np.linalg.norm(force_world))
    forward = float(thrust*np.sin(angle))
    if abs(forward) >= magnitude:
        raise ValueError('tail transverse force exceeds total force magnitude')
    beta = float(np.arctan2(fx, np.hypot(fy, fz)))
    pitch = beta-float(np.arcsin(forward/magnitude))
    roll = float(np.arctan2(-fy, fz))
    cr, sr, cp, sp = np.cos(roll), np.sin(roll), np.cos(pitch), np.sin(pitch)
    R = np.array([[cp, 0., sp], [sr*sp, cr, -sr*cp], [-cr*sp, sr, cr*cp]])
    main = float(magnitude*np.cos(beta-pitch)-thrust*np.cos(angle))
    if main < 0:
        raise ValueError('negative geometric main force')
    return R, dict(geometric_main_N=main, target_body_forward_N=forward,
        target_pitch_rad=pitch, target_roll_rad=roll,
        reconstruction_error_N=float(np.max(np.abs(R@(np.array([0., 0., main])+thrust*direction(angle))-force_world))))


def forecast_tail(plant, x, driver, angle, horizon):
    dt = plant.plan['servo_response']['prediction_dt_s']
    if horizon == 0:
        return x.copy(), x.copy(), dict(prediction_peak_power_W=0., prediction_limited_steps=0,
                                       prediction_clipped_steps=0, prediction_steps=0)
    count = round(horizon/dt)
    if count % 2 or abs(count*dt-horizon) > 1e-12:
        raise ValueError('predictor requires an even integer number of fixed steps')
    y = x.copy(); midpoint = None
    peak, limited, clipped = 0., 0, 0
    for step in range(count):
        y, record = plant.step(y, driver, angle, dt)
        peak = max(peak, record['power_peak_W'])
        limited += int(record['fraction'] < 1-1e-8)
        clipped += int(record['clipped'])
        if step+1 == count//2:
            midpoint = y.copy()
    return midpoint, y, dict(prediction_peak_power_W=float(peak), prediction_limited_steps=limited,
                            prediction_clipped_steps=clipped, prediction_steps=count)


class ResponseController(PriorityController):
    def command(self, t, x):
        if self.p.group in 'AB':
            return super().command(t, x)
        p, task, cfg = self.p, self.p.plan['task'], self.p.plan['controller']
        rp, rv, ra = reference(t, task)
        acceleration = ra+cfg['position_gain']*(rp-x[:3])+cfg['velocity_gain']*(rv-x[3:6])
        acceleration = np.clip(acceleration, -cfg['acceleration_limit_mps2'], cfg['acceleration_limit_mps2'])
        desired_force = p.mass*(acceleration+np.array([0., 0., p.g]))
        R = rotation_from_quaternion(x[6:10]); fb = R.T@desired_force
        ramp = smooth((t-task['spinup_start_s'])/(task['spinup_end_s']-task['spinup_start_s']))
        ramp *= 1-smooth((t-task['spindown_start_s'])/(task['spindown_end_s']-task['spindown_start_s']))
        _, tail, angle, _ = target_pose(desired_force, p.group, ramp,
            task['tail_bias_N'], np.deg2rad(p.servo['command_limit_deg']))
        tail_driver = np.sqrt(tail/p.kt[4])
        held_driver = np.r_[self.driver[:4], tail_driver]
        horizon = p.plan['response_horizon_s']
        mid, end, prediction = forecast_tail(p, x, held_driver, angle, horizon)
        available_tail = float(p.kt[4]*end[17]**2)
        desired_R, geometry = known_tail_pose(desired_force, available_tail, end[18])
        dt = task['control_dt_s']
        raw_rate = Rotation.from_matrix(self.last_R.T@desired_R).as_rotvec()/dt
        blend = 1-np.exp(-dt/cfg['reference_rate_filter_s'])
        self.rate_ref += blend*(raw_rate-self.rate_ref)
        self.last_R = desired_R
        error = .5*vee(desired_R.T@R-R.T@desired_R)
        rate_error = x[10:13]-R.T@desired_R@self.rate_ref
        desired_wdot = -cfg['attitude_gain']*error-cfg['rate_gain']*rate_error
        decay = np.exp(-dt/2/p.taus)
        probe = x.copy()
        probe[18:20] = mid[18:20]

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
            tail_target_N=tail, desired_angle_rad=angle, reference=np.r_[rp, rv, ra],
            desired_rotation=desired_R, desired_wdot_radps2=desired_wdot,
            response_horizon_s=horizon, predicted_mid_state=mid, predicted_end_state=end,
            predictor_driver_request=held_driver, predicted_tail_N=available_tail,
            compensation_tail_angle_rad=float(end[18]), **prediction, **geometry)


def trim_state(p, tail, angle):
    x = p.initial(); x[18] = angle
    d = direction(angle)
    column = np.r_[d, np.cross(p.r, d)-p.spin*p.kappa*d]
    main = np.linalg.solve(p.main_matrix[[2, 3, 4, 5]],
        np.array([p.mass*p.g, 0., 0., 0.])-column[[2, 3, 4, 5]]*tail)
    x[13:18] = np.sqrt(np.r_[main, tail]/p.kt)
    return x


def preflight(plan, out):
    old_hashes = read(ROOT/'runs/attitude_priority_v1/input_hashes.json')
    unchanged = {rel: hashlib.sha256((ROOT/rel).read_bytes()).hexdigest() == sha
        for rel, sha in old_hashes.items() if rel.startswith('quadcontrol_worktree/') or rel in
        ['src/single_axis_model.py', 'src/single_axis_dynamic.py', 'src/attitude_priority.py', 'configs/single_axis_dynamic_plan.json']}
    base = read(ROOT/plan['servo_response']['base_plan'])
    same = all(plan[k] == base[k] for k in ['task', 'controller', 'servo', 'module', 'power', 'acceptance', 'source'])
    algebra = []
    for fx in [-3., 0., 3.]:
        for fy in [-.2, 0., .2]:
            for tail in [0., 2., 4.]:
                for angle in [-np.pi/2, 0., np.pi/2]:
                    f = np.array([fx, fy, 10.5])
                    R, info = known_tail_pose(f, tail, angle)
                    algebra.append(info['reconstruction_error_N'])
    steady = []
    for group, angle in [('L', np.pi/2), ('C', np.deg2rad(25))]:
        p = VectorPlant(plan, group); x = trim_state(p, 2., angle)
        mid, end, _ = forecast_tail(p, x, x[13:18], angle, .01)
        steady.append(float(np.max(np.abs(end[13:20]-x[13:20]))))
    p = VectorPlant(plan, 'C'); x = p.initial()
    driver = x[13:18].copy(); driver[4] = np.sqrt(2/p.kt[4])
    _, end, log = forecast_tail(p, x, driver, 0., .01)
    cold_exact = 2*(1-np.exp(-.01/p.taus[4]))**2
    cold_error = abs(p.kt[4]*end[17]**2-cold_exact)
    motion = []
    for slow in [False, True]:
        p = VectorPlant(plan, 'C', slow); x = trim_state(p, 2., 0.)
        _, end, log = forecast_tail(p, x, x[13:18], np.deg2rad(60), .01)
        motion.append(dict(slow=slow, angle_deg=float(np.rad2deg(end[18])),
                           rate_degps=float(np.rad2deg(end[19])), **log))
    mid0, end0, _ = forecast_tail(p, x, x[13:18], 1., 0.)
    checks = dict(unchanged_physics=all(unchanged.values()), unchanged_conditions=same,
        force_reconstruction=max(algebra) < 1e-12, steady_response=max(steady) < 1e-10,
        cold_motor=cold_error < 1e-12, finite_step=0 < motion[1]['angle_deg'] < motion[0]['angle_deg'] < 60,
        zero_horizon=bool(np.array_equal(mid0, x) and np.array_equal(end0, x)))
    checks = {key: bool(value) for key, value in checks.items()}
    result = dict(passed=bool(all(checks.values())), checks=checks, unchanged_hashes=unchanged,
        algebra_count=len(algebra), max_force_error_N=max(algebra), steady_state_error=max(steady),
        cold_tail_thrust_N=float(cold_exact), cold_error_N=float(cold_error), tilt_steps=motion,
        semantics='Short predictor probes and algebra only; not additional full maneuver flights')
    write(out/'preflight.json', result); print(json.dumps(result | {'unchanged_hashes': 'recorded'}), flush=True)
    if not result['passed']:
        raise RuntimeError('response-compensation preflight failed')


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--out', type=str, required=True)
    args = parser.parse_args()
    plan = load_plan(); study = plan['servo_response']
    out = ROOT/args.out; out.mkdir(exist_ok=False)
    snapshot(out, plan)
    config = ROOT/'configs/servo_response_plan.json'
    with zipfile.ZipFile(out/'source_snapshot.zip', 'a', zipfile.ZIP_DEFLATED) as z:
        z.write(config, config.relative_to(ROOT).as_posix())
    hashes = read(out/'input_hashes.json'); hashes[config.relative_to(ROOT).as_posix()] = hashlib.sha256(config.read_bytes()).hexdigest()
    write(out/'input_hashes.json', hashes)
    manifest = dict(status='running', python=sys.version, new_physical_flights=0,
        reused_AB='runs/single_axis_dynamic_v2 and runs/single_axis_refinement_v1; unchanged delegate')
    write(out/'manifest.json', manifest)
    summaries, refinements = [], {}
    original = legacy.Controller
    try:
        preflight(plan, out)
        legacy.Controller = ResponseController
        for spec in study['cases']:
            case_plan = deepcopy(plan); case_plan['response_horizon_s'] = spec['horizon_s']
            name = spec['name']+'_1ms'; path = out/name
            summary = legacy.flight(case_plan, path, spec['group'], .001, spec['slow'])
            summary['case'] = name; summaries.append(summary)
            write(path/'case_plan.json', case_plan)
            manifest['new_physical_flights'] += 1
            write(out/'summaries.json', summaries); write(out/'manifest.json', manifest)
        for spec, result in zip(study['cases'], summaries.copy()):
            if not result['task_passed']:
                refinements[spec['name']] = dict(passed=False, status='not_run', reason='common task failed')
                continue
            case_plan = deepcopy(plan); case_plan['response_horizon_s'] = spec['horizon_s']
            name = spec['name']+'_0p5ms'; path = out/name
            summary = legacy.flight(case_plan, path, spec['group'], .0005, spec['slow'])
            summary['case'] = name; summaries.append(summary)
            write(path/'case_plan.json', case_plan)
            manifest['new_physical_flights'] += 1
            refinements[spec['name']] = compare_steps(plan, out/(spec['name']+'_1ms'), path)
            refinements[spec['name']]['half_task_passed'] = summary['task_passed']
            write(out/'summaries.json', summaries); write(out/'refinement.json', refinements)
            write(out/'manifest.json', manifest)
        write(out/'refinement.json', refinements)
        manifest['status'] = 'completed'
    except Exception:
        manifest['status'] = 'failed'
        (out/'error.txt').write_text(traceback.format_exc(), encoding='utf-8')
        raise
    finally:
        legacy.Controller = original
        write(out/'manifest.json', manifest)
    print(json.dumps({'manifest': manifest, 'refinement': refinements}), flush=True)


if __name__ == '__main__':
    main()
