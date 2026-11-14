"""Bounded extended-inversion modelling, solves and original-plant replays."""
import os
for key in ['OMP_NUM_THREADS', 'OPENBLAS_NUM_THREADS', 'MKL_NUM_THREADS']:
    os.environ[key] = '1'
import argparse
from copy import deepcopy
import hashlib
import json
from pathlib import Path
import subprocess
import sys
import time
import traceback
import zipfile
import casadi as ca
import numpy as np

from longer_inversion_model import FullCase, PLAN, ROOT, REPO, read, write, MidpointPlant
from offline_pitch_run import trajectory_difference
from full_inversion_baseline import PredictiveRateController
from analyze_full_inversion import dense_metrics
from analyze_focused_pitch import audit
from experiments.tail_auxiliary.maneuver_baseline import run_case, phase_reference, attitude_distance_deg
from experiments.tail_auxiliary.midpoint_response import MidpointHorizon
from experiments.tail_auxiliary.dynamic_allocation import PredictiveAllocation
from core.mixer import Wrench

ACCEPTANCE = read(ROOT / 'configs/full_inversion_plan.json')


def snapshot(out):
    paths = {Path(__file__).resolve(), ROOT / 'configs/longer_inversion_plan.json', ROOT / 'configs/full_inversion_plan.json'}
    for module in list(sys.modules.values()):
        name = getattr(module, '__file__', None)
        if name:
            p = Path(name).resolve()
            if p.suffix == '.py' and (p.is_relative_to(REPO) or p.parent == ROOT / 'src'):
                paths.add(p)
    with zipfile.ZipFile(out / 'source_snapshot.zip', 'w', zipfile.ZIP_DEFLATED) as z:
        hashes = {}
        for p in sorted(paths):
            name, data = p.relative_to(ROOT).as_posix(), p.read_bytes()
            z.writestr(name, data); hashes[name] = hashlib.sha256(data).hexdigest()
    write(out / 'source_hashes.json', hashes)
    write(out / 'plan.json', PLAN)
    sources = [ROOT / PLAN['source'], ROOT / 'runs/longer_inversion_base_v1']
    files = [p for folder in sources for p in folder.rglob('*') if p.is_file() and p.suffix in ['.npz', '.json', '.yaml']]
    write(out / 'input_hashes.json', {p.relative_to(ROOT).as_posix():hashlib.sha256(p.read_bytes()).hexdigest() for p in files})


def legacy_analysis(out):
    batch = ROOT / 'runs/longer_inversion_base_v1'
    assert read(batch / 'manifest.json')['status'] == 'completed'
    p = read(batch / 'protocol.json')
    from core.params import ParamLoader
    base = ParamLoader().load(batch / 'quad_params.yaml')
    rows, audits = [], []
    for s in read(batch / 'summary.json'):
        folder = batch / s['id']
        row, _, _, cross, _ = dense_metrics(folder, ACCEPTANCE)
        _, check = audit(folder, p, base)
        check['checks']['dense_metric_crosscheck'] = cross['passed']
        row['physical_audit_passed'] = all(check['checks'].values())
        row['passed'] = row['raw_passed'] and row['dense_passed'] and row['physical_audit_passed']
        rows.append(row); audits.append(check)
    result = dict(all_task_passed=all(r['passed'] for r in rows), all_audits_passed=all(r['physical_audit_passed'] for r in rows), runs=rows, audits=audits)
    write(out / 'legacy_results.json', result)
    assert result['all_audits_passed'], 'Stop joint solves if legacy physical audit fails'
    return result


def preflight(out):
    legacy = legacy_analysis(out)
    rows = []
    for v in 'ABC':
        c = FullCase(v, PLAN['source'], source_vehicle=v)
        end, _, _, energy, _, raw = c.f10.mapaccum(len(c.uwarm))(c.xwarm[0], c.uwarm.T)
        x = np.vstack([c.xwarm[0], np.asarray(end).T])
        diff = trajectory_difference(x, c.xwarm)
        ledger = float(np.maximum(np.asarray(raw), 0).sum()*.001)
        error = abs(float(ca.sum2(energy))-c.warm['summary']['model_electric_energy_J'])
        rows.append(dict(vehicle=v, prediction=diff, energy_error_J=error,
                         signed_ledger_error_J=abs(ledger-float(ca.sum2(energy))),
                         passed=bool(diff['position_m'] < 1e-5 and diff['attitude_deg'] < 1e-4 and
                                     diff['body_rate_radps'] < 1e-6 and diff['motor_radps'] < 1e-8 and error < 1e-6)))
    b, c = FullCase('B'), FullCase('C')
    bb = b.f10.map(len(b.uwarm))(b.xwarm[:-1].T, b.uwarm.T)
    cb = c.f10.map(len(c.uwarm))(c.xwarm[:-1].T, c.uwarm.T)
    embed = float(np.abs(np.asarray(bb[0])-np.asarray(cb[0])[:17]).max())
    q = ca.MX.sym('scaled_state_driver', b.nx+b.nr)
    outputs = b.f10(q[:b.nx]*ca.DM(b.scale), q[b.nx:]*1000)
    val = ca.vertcat(outputs[0]/ca.DM(b.scale), ca.vec(outputs[5])/100)
    direction = np.sin(np.arange(b.nx+b.nr)*.7)*.01
    derivative = ca.Function('full_interval_directional', [q], [val, ca.jtimes(val, q, ca.DM(direction))])
    point = np.r_[b.xwarm[285]/b.scale, b.uwarm[285]/1000]
    eps = 1e-5
    numeric = (np.asarray(derivative(point+eps*direction)[0])-np.asarray(derivative(point-eps*direction)[0]))/(2*eps)
    exact = np.asarray(derivative(point)[1])
    derr = float(np.max(np.abs(numeric-exact))/max(1., np.max(np.abs(exact))))
    problem = b.build_problem(0)
    opt = problem['opt']
    gv = np.asarray(opt.debug.value(opt.g, opt.initial())).ravel()
    lo, hi = np.asarray(opt.debug.value(opt.lbg)).ravel(), np.asarray(opt.debug.value(opt.ubg)).ravel()
    violation = np.maximum.reduce([lo-gv, gv-hi, np.zeros_like(gv)])
    defect = float(np.max(np.abs(opt.debug.value(problem['defects'], opt.initial()))))
    rho = float(opt.debug.value(problem['rho'], opt.initial()))
    tt = problem['dense_times']
    windows = dict(inverted_samples=int(np.sum((tt >= 3.15-1e-9)&(tt <= 3.45+1e-9))),
                   recovery_samples=int(np.sum(tt >= 15.1-1e-9)), end_s=float(tt[-1]),
                   reference_at_return=phase_reference(3.45, b.cfg), reference_at_recovery=phase_reference(4.1, b.cfg))
    passed = bool(all(r['passed'] and r['signed_ledger_error_J'] < 1e-7 for r in rows) and embed < 1e-10 and
                  derr < 2e-5 and defect < 1e-10 and np.isfinite(gv).all() and
                  windows['inverted_samples'] == 301 and windows['recovery_samples'] == 1001 and abs(tt[-1]-16.1) < 1e-9)
    result = dict(passed=passed, archived_checks=rows, zero_tail_BC_error=embed,
                  directional_derivative_relative_error=derr, extended_B_scaled_defect=defect,
                  extended_B_initial_hard_violation=float(violation[:problem['hard_count']].max()),
                  initial_rho=rho, variables=int(opt.nx), constraints=int(opt.ng), windows=windows,
                  joint_solves_required=not legacy['all_task_passed'], new_physical_replays=0)
    write(out / 'verification.json', result)
    print(json.dumps(result), flush=True)
    assert passed, 'Whole-task transcription gate failed'


class DriverPlant(MidpointPlant):
    def __init__(self, case, commands):
        super().__init__(case.params, case.cg, case.positions, deepcopy(case.cfg['physical']))
        self.commands = commands

    def __call__(self, torque, desired, params, main_cap):
        u = self.commands[round(self.time/self.dtc)]
        if not np.isfinite(u).all() or np.any(u < 0) or np.any(u > self.wmax+1e-8):
            raise RuntimeError('Invalid scheduled driver, no silent repair')
        h = MidpointHorizon(self, self.observed_old, self.observed_rate, self.dt, self.dtc, main_cap)
        wrench = h.evaluate(u/1000)[0]
        n = u[:4]**2
        self.command = self.kt[4]*u[4]**2
        allocation = PredictiveAllocation('scheduled', n, 1., Wrench(desired, np.asarray(torque)), n.copy(),
                                          Wrench(float(wrench[2]), wrench[3:]), ())
        return allocation, dict(torque_scale=1., schedule_driven=1, shadow_collective_requested_N=desired,
                                collective_coordinated_N=float(wrench[2]), tail_command_N=float(self.command))


def replay(case, commands, out, dt=.001):
    cfg = deepcopy(case.cfg)
    cfg['physics_dt_s'] = dt
    cfg['id'] = out.parent.name+'_'+out.name
    cfg['actual_execution'] = dict(mode='Direct scheduled motor drivers; no feedback allocation',
        inactive='Legacy position/attitude controllers compute shadow diagnostics only; their requested wrench and integrator resets do not command the plant',
        note='No physical state reset; original Python clock,dynamics,motor and power backstop execute all intervals')
    aux = DriverPlant(case, commands)
    initial = aux.passive.inverse @ np.array([case.params.body.mass_kg*case.params.environment.gravity_mps2, 0, 0, 0])
    summary = run_case(cfg, out, case.params, rotor_positions=case.positions, coordinator=aux, initial_n=initial,
                       auxiliary=aux, rotor_model=aux, rate_controller_type=PredictiveRateController)
    summary.update(vehicle=case.vehicle, model_electric_energy_J=aux.electric_energy,
                   peak_model_electric_W=max(float(sum(r[16:21])) for r in aux.extra_rows),
                   power_limited_steps=sum(int(r[-3] < 1-1e-8) for r in aux.extra_rows),
                   compensation_clipped_steps=sum(bool(r[-2]) for r in aux.extra_rows))
    write(out / 'summary.json', summary)
    np.savez_compressed(out / 'commands.npz', driver_radps=commands, time_s=np.arange(len(commands))*.01)
    row, events, account, cross, _ = dense_metrics(out, ACCEPTANCE, recorded_wrench_target=False)
    a = np.load(out / 'physics.npz')['samples']
    m = np.load(out / 'midpoint_physics.npz')['samples']
    states = np.vstack([np.c_[a[::round(.01/dt), 1:14], m[::round(.01/dt), 1:6]],
                        np.r_[summary['final_state'], m[-1, 11:16]]])
    np.savez_compressed(out / 'control_states.npz', states=states)
    actual, old, mid, end = m[:, 16:21], m[:, 1:6], m[:, 6:11], m[:, 11:16]
    ledger = np.load(out / 'actuator_physics.npz')['samples']
    expected_power = np.maximum(aux.kq*mid**3+.5*aux.J*(end**2-old**2)/dt, 0)/aux.eta
    checks = dict(finite=bool(np.isfinite(a).all() and np.isfinite(m).all() and np.isfinite(ledger).all()),
                  command_execution=bool(len(m) == round(cfg['duration_s']/dt) and
                                          np.allclose(actual, np.repeat(commands, round(.01/dt), axis=0), rtol=0, atol=1e-8)),
                  motor_continuity=bool(np.allclose(old[1:], end[:-1], rtol=0, atol=1e-11)),
                  exact_motor=bool(np.allclose(end, actual+(old-actual)*np.exp(-dt/aux.taus), rtol=0, atol=1e-10)),
                  midpoint=bool(np.allclose(mid, actual+(old-actual)*np.exp(-.5*dt/aux.taus), rtol=0, atol=1e-10)),
                  power_ledger=bool(np.allclose(ledger[:, 16:21], expected_power, atol=1e-7, rtol=0)),
                  energy=abs(float(expected_power.sum()*dt)-aux.electric_energy) < 1e-7,
                  cap=bool(expected_power.sum(axis=1).max() <= 300+1e-6),
                  dense_crosscheck=cross['passed'], no_governor=summary['power_limited_steps'] == 0,
                  no_clipping=summary['compensation_clipped_steps'] == 0)
    target, measured = case.xwarm[250], states[250]
    guard = dict(position_m=float(np.linalg.norm(target[:3]-measured[:3])),
                 velocity_mps=float(np.linalg.norm(target[3:6]-measured[3:6])),
                 attitude_deg=attitude_distance_deg(target[6:10], measured[6:10]),
                 rate_radps=float(np.linalg.norm(target[10:13]-measured[10:13])))
    guard['passed'] = all(guard[k] <= PLAN['preparation_guard'][k]+1e-8 for k in guard)
    row.update(physical_checks=checks, preparation_guard=guard,
               passed=bool(row['raw_passed'] and row['dense_passed'] and all(checks.values()) and guard['passed']))
    write(out / 'dense_result.json', dict(result=row, events=events, phase_accounting=account))
    return row, states


def solve(vehicle, seed, out):
    assert read(ROOT / 'runs/longer_inversion_preflight_v1/verification.json')['passed']
    c = FullCase(vehicle)
    built = c.build_problem(seed)
    opt = built['opt']; start = time.monotonic()
    settings = {k:v for k,v in PLAN['solver_if_needed'].items() if k in
                ['max_iter','max_cpu_time','tol','constr_viol_tol','acceptable_iter','hessian_approximation','mu_strategy']}
    settings.update(print_level=3, bound_relax_factor=0., honor_original_bounds='yes')
    opt.solver('ipopt', {'print_time':False, 'detect_simple_bounds':False}, settings)
    history = []
    def callback(i):
        if i % 10 == 0:
            row = dict(iteration=int(i), rho=float(opt.debug.value(built['rho'])), elapsed_s=time.monotonic()-start)
            history.append(row); write(out / 'progress.json', history); print(json.dumps(row), flush=True)
    opt.callback(callback)
    try:
        solution = opt.solve()
    except RuntimeError:
        (out / 'solver_error.txt').write_text(traceback.format_exc(), encoding='utf-8')
        solution = opt.debug
    stats = opt.stats()
    (out / 'solver_stats.json').write_text(json.dumps(stats, default=lambda x:x.item() if isinstance(x,np.generic) else x.tolist(), indent=2), encoding='utf-8')
    predicted, controls = np.asarray(solution.value(built['X'])).T, np.asarray(solution.value(built['U'])).T
    gv = np.asarray(solution.value(opt.g)).ravel()
    lo, hi = np.asarray(solution.value(opt.lbg)).ravel(), np.asarray(solution.value(opt.ubg)).ravel()
    viol = np.maximum.reduce([lo-gv, gv-hi, np.zeros_like(gv)])
    result = dict(vehicle=vehicle, seed=seed, return_status=stats['return_status'], solver_success=bool(stats['success']),
                  iterations=int(stats['iter_count']), elapsed_s=time.monotonic()-start,
                  rho=float(solution.value(built['rho'])), objective=float(solution.value(built['objective'])),
                  max_scaled_defect=float(np.max(np.abs(solution.value(built['defects'])))),
                  max_hard_violation=float(viol[:built['hard_count']].max()), max_nlp_violation=float(viol.max()),
                  max_unrelaxed_task_violation=max(0.,float(np.max(solution.value(built['task'])))),
                  departure=float(solution.value(built['departure'])), validated_candidate=False)
    np.savez_compressed(out / 'candidate.npz', states=predicted, driver_radps=controls, time_s=built['time_s'])
    write(out / 'candidate.json', result)
    commands = c.warm['commands'].copy(); commands[c.begin:, :c.nr] = controls
    np.savez_compressed(out / 'full_commands.npz', driver_radps=commands)
    bounded = bool(np.isfinite(commands).all() and commands.min() >= 0 and np.max(commands-c.aux.wmax) <= 1e-8)
    if bounded:
        row, states = replay(c, commands, out / 'replay')
        diff = trajectory_difference(predicted, states[c.begin:, :c.nx]) if len(states) == len(c.xwarm) else None
        match = bool(diff is not None and diff['position_m'] <= .001 and diff['velocity_mps'] <= .001 and
                     diff['attitude_deg'] <= .01 and diff['body_rate_radps'] <= .001 and diff['motor_radps'] <= .001)
        result.update(replay=row, prediction_difference=diff, prediction_passed=match, validated_candidate=row['passed'] and match)
    else:
        result['replay_skipped'] = 'Invalid requested driver; no silent repair'
    write(out / 'result.json', result)
    print(json.dumps(result), flush=True)


def main():
    p = argparse.ArgumentParser(); p.add_argument('stage', choices=['preflight','solve','half','embed'])
    p.add_argument('--vehicle', choices=list('ABC')); p.add_argument('--seed', type=int, choices=[0,1])
    p.add_argument('--source', type=Path); p.add_argument('--out', type=Path, required=True)
    args = p.parse_args(); out = args.out; out.mkdir(exist_ok=False)
    manifest = dict(status='running', stage=args.stage, vehicle=args.vehicle, seed=args.seed, date=PLAN['date'],
                    python=sys.version, numpy=np.__version__, casadi=ca.__version__,
                    physics_commit=subprocess.check_output(['git','rev-parse','HEAD'],cwd=REPO,text=True).strip())
    write(out / 'manifest.json', manifest); snapshot(out)
    try:
        if args.stage == 'preflight': preflight(out)
        elif args.stage == 'solve': solve(args.vehicle, args.seed, out)
        else:
            c = FullCase(args.vehicle)
            commands = np.load(args.source / 'full_commands.npz')['driver_radps']
            row, states = replay(c, commands, out / 'replay', .0005 if args.stage == 'half' else .001)
            result = dict(vehicle=args.vehicle, summary=row)
            if args.stage == 'half':
                old = np.load(args.source / 'replay/control_states.npz')['states']
                diff = trajectory_difference(old, states) if len(old) == len(states) else None
                result.update(difference=diff, step_passed=bool(row['passed'] and diff and diff['position_m'] <= .04 and
                              diff['attitude_deg'] <= .4 and diff['body_rate_radps'] <= .15))
            write(out / 'result.json', result)
        manifest['status'] = 'completed'
    except Exception:
        manifest['status'] = 'failed'; (out / 'error.txt').write_text(traceback.format_exc(), encoding='utf-8'); raise
    finally:
        write(out / 'manifest.json', manifest)


if __name__ == '__main__':
    main()
