"""Common geometric attitude priority, with unchanged physical flight runner."""
import os
for key in ['OMP_NUM_THREADS', 'OPENBLAS_NUM_THREADS', 'MKL_NUM_THREADS']:
    os.environ[key] = '1'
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
from single_axis_model import VectorPlant, direction
from core.state.quaternion import rotation_from_quaternion, quaternion_from_euler_zyx


def load_plan():
    study = read(ROOT/'configs/attitude_priority_plan.json')
    plan = read(ROOT/study['base_plan'])
    plan['study_id'] = study['study_id']
    plan['budget'] = study['budget']
    plan['attitude_priority'] = study
    return plan


def target_pose(force_world, group, ramp, bias_N, angle_limit):
    """Exact force split in the original Rx(roll)Ry(pitch) attitude convention.

    In the roll-corrected x-z plane, F=(Fx,0,Fperp), with polar angle beta.
    Choosing f=clip(Fx,available tail x interval) gives the smallest |pitch|.
    The desired-pose identity R*(U*ez+T*d(alpha))=F is exact, even at caps.
    This is geometric feasibility only, not finite-time wrench reachability.
    """
    fx, fy, fz = np.asarray(force_world)
    if fz <= 0:
        raise ValueError('upright force splitter requires positive world vertical force')
    perpendicular = float(np.hypot(fy, fz))
    magnitude = float(np.linalg.norm(force_world))
    roll = float(np.arctan2(-fy, fz))
    if group == 'C':
        tail = bias_N*ramp
        cap = tail*np.sin(angle_limit)
        forward = float(np.clip(fx, -cap, cap))
        angle = float(np.arcsin(np.clip(forward/tail, -1., 1.))) if tail > 1e-12 else 0.
    elif group == 'L':
        forward = float(np.clip(fx, 0., 4.*ramp))
        tail, angle = forward, np.pi/2
    else:
        forward, tail, angle = 0., 0., 0.
    beta = float(np.arctan2(fx, perpendicular))
    pitch = beta-float(np.arcsin(np.clip(forward/magnitude, -1., 1.)))
    cr, sr, cp, sp = np.cos(roll), np.sin(roll), np.cos(pitch), np.sin(pitch)
    desired_R = np.array([[cp, 0., sp], [sr*sp, cr, -sr*cp], [-cr*sp, sr, cr*cp]])
    main = magnitude*np.cos(beta-pitch)-tail*np.cos(angle)
    if main < 0:
        raise ValueError('geometric split requires negative main thrust')
    return desired_R, float(tail), float(angle), dict(
        geometric_main_N=float(main), target_body_forward_N=forward,
        target_pitch_rad=pitch, target_roll_rad=roll,
        reconstruction_error_N=float(np.max(np.abs(desired_R@(np.array([0., 0., main])+tail*direction(angle))-force_world))))


class PriorityController(legacy.Controller):
    def command(self, t, x):
        # Exact delegation justifies reusing existing A/B physical trajectories.
        if self.p.group in 'AB':
            return super().command(t, x)
        p, task, cfg = self.p, self.p.plan['task'], self.p.plan['controller']
        rp, rv, ra = reference(t, task)
        acceleration = ra+cfg['position_gain']*(rp-x[:3])+cfg['velocity_gain']*(rv-x[3:6])
        acceleration = np.clip(acceleration, -cfg['acceleration_limit_mps2'], cfg['acceleration_limit_mps2'])
        desired_force = p.mass*(acceleration+np.array([0., 0., p.g]))
        R = rotation_from_quaternion(x[6:10])
        fb = R.T@desired_force
        ramp = smooth((t-task['spinup_start_s'])/(task['spinup_end_s']-task['spinup_start_s']))
        ramp *= 1-smooth((t-task['spindown_start_s'])/(task['spindown_end_s']-task['spindown_start_s']))
        desired_R, tail, angle, geometry = target_pose(desired_force, p.group, ramp,
            task['tail_bias_N'], np.deg2rad(p.servo['command_limit_deg']))
        # Downstream attitude feedback and main-motor prediction are unchanged.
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
            desired_rotation=desired_R, desired_wdot_radps2=desired_wdot, **geometry)


def preflight(plan, out):
    old_hashes = read(ROOT/'runs/single_axis_dynamic_v2/input_hashes.json')
    unchanged = {rel: hashlib.sha256((ROOT/rel).read_bytes()).hexdigest() == sha
                 for rel, sha in old_hashes.items()
                 if rel.startswith('quadcontrol_worktree/') or rel in
                 ['src/single_axis_model.py', 'src/single_axis_dynamic.py', 'configs/single_axis_dynamic_plan.json']}
    base = read(ROOT/plan['attitude_priority']['base_plan'])
    same_parameters = all(plan[k] == base[k] for k in ['task', 'controller', 'servo', 'module', 'power', 'acceptance', 'source'])
    grid = []; reset = []
    for group in 'ABLC':
        p = VectorPlant(plan, group)
        for fx in [-5., -1., 0., 1., 5.]:
            for fy in [-.3, 0., .3]:
                for ramp in [0., .5, 1.]:
                    f = np.array([fx, fy, p.mass*p.g])
                    R, tail, angle, info = target_pose(f, group, ramp, 2., np.deg2rad(80))
                    b3 = f/np.linalg.norm(f); b2 = np.cross(b3, [1., 0., 0.]); b2 /= np.linalg.norm(b2)
                    old_R = np.column_stack([np.cross(b2, b3), b2, b3])
                    row = dict(group=group, fx_N=fx, fy_N=fy, ramp=ramp,
                        force_error_N=info['reconstruction_error_N'], tail_N=tail, alpha_rad=angle,
                        pitch_rad=info['target_pitch_rad'],
                        zero_tail_pose_error=float(np.max(np.abs(R-old_R))) if tail == 0 else None,
                        main_nonnegative=info['geometric_main_N'] >= 0)
                    grid.append(row)
    for group in 'LC':
        for pitch in [-10., 0., 10.]:
            p = VectorPlant(plan, group); x = p.initial()
            x[6:10] = quaternion_from_euler_zyx(0., np.deg2rad(pitch), 0.)
            ctrl = PriorityController(p)
            _, _, log = ctrl.command(1.5, x)
            reset.append(dict(group=group, current_pitch_deg=pitch,
                target_rotation_error=float(np.max(np.abs(log['desired_rotation']-np.eye(3)))),
                desired_pitch_accel_radps2=float(log['desired_wdot_radps2'][1])))
    checks = dict(unchanged_physics=all(unchanged.values()), unchanged_conditions=same_parameters,
        force_reconstruction=all(r['force_error_N'] < 1e-12 for r in grid),
        zero_tail_geometry=all(r['zero_tail_pose_error'] is None or r['zero_tail_pose_error'] < 1e-12 for r in grid),
        positive_main=all(r['main_nonnegative'] for r in grid),
        tail_bounds=all(r['tail_N'] <= 4*r['ramp']+1e-12 and
            (r['group'] != 'C' or abs(r['alpha_rad']) <= np.deg2rad(80)+1e-12) for r in grid),
        level_reset=all(r['target_rotation_error'] < 1e-12 and
            (r['current_pitch_deg'] == 0 or r['desired_pitch_accel_radps2']*r['current_pitch_deg'] < 0) for r in reset))
    result = dict(passed=bool(all(checks.values())), checks=checks, unchanged_hashes=unchanged,
        algebraic_samples=grid, reset_probes=reset,
        semantics='No new physical flight or repeated conservation integration in preflight')
    write(out/'preflight.json', result)
    print(json.dumps({'preflight': result['passed'], 'checks': checks, 'reset': reset}), flush=True)
    if not result['passed']:
        raise RuntimeError('attitude-priority preflight failed')


def compare_steps(plan, full_path, half_path):
    full = np.load(full_path/'trajectory.npz')['samples']
    half = np.load(half_path/'trajectory.npz')['samples'][::2]
    if full.shape != half.shape:
        return dict(passed=False, reason='time coverage differs')
    dots = np.abs(np.sum(full[:, 7:11]*half[:, 7:11], axis=1))
    result = dict(position_m=float(np.linalg.norm(full[:, 1:4]-half[:, 1:4], axis=1).max()),
        attitude_deg=float(np.rad2deg(2*np.arccos(np.clip(dots, -1, 1))).max()),
        rate_radps=float(np.linalg.norm(full[:, 11:14]-half[:, 11:14], axis=1).max()),
        energy_relative=float(abs(full[-1, 21]-half[-1, 21])/max(abs(half[-1, 21]), 1e-12)))
    result['passed'] = all(result[k] <= plan['acceptance']['dt_'+k] for k in result)
    return result


def main():
    plan = load_plan(); study = plan['attitude_priority']
    out = ROOT/'runs/attitude_priority_v1'; out.mkdir(exist_ok=False)
    snapshot(out, plan)
    config = ROOT/'configs/attitude_priority_plan.json'
    with zipfile.ZipFile(out/'source_snapshot.zip', 'a', zipfile.ZIP_DEFLATED) as z:
        z.write(config, config.relative_to(ROOT).as_posix())
    hashes = read(out/'input_hashes.json')
    hashes[config.relative_to(ROOT).as_posix()] = hashlib.sha256(config.read_bytes()).hexdigest()
    write(out/'input_hashes.json', hashes)
    manifest = dict(status='running', python=sys.version, new_physical_flights=0,
        reused_AB_paths=[f"{study['baseline_1ms']}/{g}_1ms" for g in 'AB']+
                        [f"{study['baseline_half']}/{g}_0p5ms" for g in 'AB'])
    write(out/'manifest.json', manifest)
    summaries, refinements = [], {}
    original_controller = legacy.Controller
    try:
        preflight(plan, out)
        legacy.Controller = PriorityController  # Process-local injection only.
        for name in study['order']:
            group, slow = name[0], name.endswith('slow')
            summary = legacy.flight(plan, out/f'{name}_1ms', group, .001, slow)
            summary['case'] = f'{name}_1ms'; summaries.append(summary)
            manifest['new_physical_flights'] += 1
            write(out/'summaries.json', summaries); write(out/'manifest.json', manifest)
        for name, result in zip(study['order'], summaries.copy()):
            if not result['task_passed']:
                refinements[name] = dict(passed=False, status='not_run', reason='1ms common task failed')
                continue
            group, slow = name[0], name.endswith('slow')
            summary = legacy.flight(plan, out/f'{name}_0p5ms', group, .0005, slow)
            summary['case'] = f'{name}_0p5ms'; summaries.append(summary)
            manifest['new_physical_flights'] += 1
            refinements[name] = compare_steps(plan, out/f'{name}_1ms', out/f'{name}_0p5ms')
            refinements[name]['half_task_passed'] = summary['task_passed']
            write(out/'summaries.json', summaries); write(out/'refinement.json', refinements)
            write(out/'manifest.json', manifest)
        write(out/'refinement.json', refinements)
        manifest['status'] = 'completed'
    except Exception:
        manifest['status'] = 'failed'
        (out/'error.txt').write_text(traceback.format_exc(), encoding='utf-8')
        raise
    finally:
        legacy.Controller = original_controller
        write(out/'manifest.json', manifest)
    print(json.dumps({'manifest': manifest, 'refinement': refinements}), flush=True)


if __name__ == '__main__':
    main()
