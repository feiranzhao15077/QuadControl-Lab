"""Bounded whole-task driver optimization, with archived original-plant validation."""
import os
for name in ['OMP_NUM_THREADS', 'OPENBLAS_NUM_THREADS', 'MKL_NUM_THREADS']:
    os.environ[name] = '1'
import argparse
import hashlib
import json
import subprocess
import sys
import time
import traceback
from pathlib import Path

import casadi as ca
import numpy as np
from braking_feasibility import Diagnostic
from offline_pitch_model import ROOT, REPO, read, write
from offline_pitch_run import trajectory_difference
from prespin_braking_model import Problem, reference
from prespin_braking_run import replay, evaluate_prediction, snapshot as base_snapshot

PLAN = read(ROOT / 'configs/joint_preparation_plan.json')


class Joint:
    def __init__(self, vehicle, seed, source=None):
        key = {'A': 'A', 'B': 'B', 'C': 'C_prespun'}[vehicle]
        prior = Diagnostic(key, 5)
        self.p, self.c, self.interval = prior.p, prior.c, prior.interval
        self.p.plan = {'task': read(ROOT / 'configs/prespin_braking_plan.json'), 'joint': PLAN}
        self.v, self.seed, self.nr, self.N = vehicle, seed, self.c.nr, 104
        self.dt = .005
        self.source = Path(source).resolve() if source else None
        if self.source is not None:
            drivers = np.load(self.source / 'replay/commands.npz')['driver_radps']
        elif vehicle in 'AB' and seed == 1:
            old = Diagnostic(vehicle, 5)
            self.source = old.source
            drivers = np.vstack([old.prefix, old.warm])
        else:
            self.source = ROOT / PLAN['sources'][vehicle + str(seed)]
            drivers = np.load(self.source / 'replay/commands.npz')['driver_radps']
        self.warm = np.zeros((self.N, self.nr))
        self.warm[:, :min(self.nr, drivers.shape[1])] = drivers[:, :self.nr]
        assert self.warm.shape == (104, self.nr) and np.isfinite(self.warm).all()
        assert np.min(self.warm) >= 0 and np.max(self.warm - self.c.aux.wmax[:self.nr]) <= 1e-8

    def build(self):
        n, N = self.nr, self.N
        us = ca.MX.sym('drivers', n, N)
        U = us * 1000
        end, dense, raw, rawhalf = self.interval.mapaccum(N)(self.p.initial, U)
        e = ca.MX.sym('e', n, 520)
        eh = ca.MX.sym('eh', n, 1040)
        rho = ca.MX.sym('rho')
        z = ca.vertcat(ca.vec(us), ca.vec(e), ca.vec(eh), rho)
        g, low, high = [], [], []

        def constraint(expr, lower=-np.inf, upper=0.):
            g.append(ca.vec(expr))
            low.extend([lower] * expr.numel())
            high.extend([upper] * expr.numel())

        constraint(e - raw / 100, 0, np.inf)
        constraint(eh - rawhalf / 100, 0, np.inf)
        constraint(ca.sum1(e), -np.inf, 2.995)
        constraint(ca.sum1(eh), -np.inf, 2.995)
        constraint(ca.DM(self.c.aux.kt[:4]).T @ (U[:4, :] ** 2) / 20, -np.inf, (20 - 1e-6) / 20)
        constraint(dense[2, :], 7.51, np.inf)
        constraint(ca.sum1(dense[:2, :] ** 2) / .59 ** 2, -np.inf, 1.)
        constraint(ca.sum1(dense[3:6, :] ** 2) / 1.99 ** 2, -np.inf, 1.)
        times = np.arange(1, 521) * .001
        q, _, _, pv = reference(times, .02, self.c.params.environment.gravity_mps2)
        normq = dense[6:10, :] / ca.repmat(ca.sqrt(ca.sum1(dense[6:10, :] ** 2)), 4, 1)
        angle = 1 - ca.sum1(normq * ca.DM(q.T)) ** 2
        pre = list(range(300))
        brake, hold = list(range(300, 319)), list(range(319, 520))
        preparation = ca.vertcat(
            ca.vec(ca.sum1((dense[:3, pre] - ca.DM(pv[pre, :3].T)) ** 2) / .004 ** 2 - 1),
            ca.vec(ca.sum1((dense[3:6, pre] - ca.DM(pv[pre, 3:].T)) ** 2) / .008 ** 2 - 1),
            ca.vec(angle[:, pre] / np.sin(np.deg2rad(.24) / 2) ** 2 - 1),
            ca.vec(ca.sum1((dense[10:13, pre] - ca.repmat(ca.DM([0, 2, 0]), 1, 300)) ** 2) / .016 ** 2 - 1))
        constraint(preparation)
        self.hard_count = len(low)
        tasks = ca.vertcat(ca.vec((-.016 - dense[11, brake]) / 2), ca.vec((dense[11, brake] - 2.04) / 2),
                          ca.vec(ca.sum1(dense[[10, 12], brake] ** 2) / .04 ** 2 - 1),
                          ca.vec(ca.sum1(dense[10:13, hold] ** 2) / .04 ** 2 - 1),
                          ca.vec(angle[:, hold] / np.sin(.016 / 2) ** 2 - 1))
        constraint(tasks - rho)
        self.driver_map = ca.Function('joint_driver_map', [us], [end, dense, raw, rawhalf, tasks, preparation])
        _, _, r, rh, task, _ = self.driver_map(self.warm.T / 1000)
        ev = np.maximum(np.asarray(r) / 100, 0).ravel(order='F')
        ehv = np.maximum(np.asarray(rh) / 100, 0).ravel(order='F')
        x0 = np.r_[self.warm.ravel() / 1000, ev + 1e-8, ehv + 1e-8, max(0., float(np.max(np.asarray(task)))) + 1]
        args = dict(x0=x0, lbx=np.zeros(len(x0)),
                    ubx=np.r_[np.tile(self.c.aux.wmax[:n] / 1000, N), np.full(len(ev) + len(ehv) + 1, np.inf)],
                    lbg=np.array(low), ubg=np.array(high))
        self.trial = ca.Function('joint_trial', [z], [end, dense, raw, rawhalf, tasks, preparation])
        self.constraints = ca.Function('joint_constraints', [z], [ca.vertcat(*g)])
        return {'x': z, 'f': rho, 'g': ca.vertcat(*g)}, args


def snapshot(out, source=None):
    base_snapshot(out)
    files = [Path(__file__), ROOT / 'src/braking_feasibility.py', ROOT / 'src/smooth_prespin_model.py',
             ROOT / 'configs/joint_preparation_plan.json', ROOT / 'configs/braking_feasibility_plan.json']
    sources = {ROOT / p for p in PLAN['sources'].values()}
    sources |= {ROOT / f'runs/smooth_prespin_{v}30_new_v1' for v in 'AB'}
    if source:
        sources.add(Path(source).resolve())
    for folder in sorted(sources):
        files += [folder / n for n in ['result.json', 'replay/commands.npz', 'replay/physics.npz']]
    hashes = {}
    for i, p in enumerate(files):
        b = p.read_bytes()
        (out / f'input_{i}_{p.name}').write_bytes(b)
        hashes[p.relative_to(ROOT).as_posix()] = hashlib.sha256(b).hexdigest()
    write(out / 'input_hashes.json', hashes)
    write(out / 'joint_plan.json', PLAN)


def preflight(out):
    rows = []
    models = {}
    for v, seed in [('A', 0), ('B', 0), ('C', 1)]:
        d = Joint(v, seed)
        d.build()
        end, dense, _, _, task, prep = d.driver_map(d.warm.T / 1000)
        x = np.vstack([d.p.initial, np.asarray(dense).T])
        original = np.load(d.source / 'replay/physics.npz')['states'][:, :d.c.nx]
        diff, passed = evaluate_prediction(x, original)
        oldtask = np.load(d.source / 'candidate.npz')['normalized_task_violations']
        task_error = float(np.max(np.abs(np.asarray(task).ravel() - oldtask)))
        q, _, _, pv = reference(np.arange(1, 301) * .001, .02, d.c.params.environment.gravity_mps2)
        xx = x[1:301]
        normq = xx[:, 6:10] / np.linalg.norm(xx[:, 6:10], axis=1)[:, None]
        numerical = np.r_[np.sum((xx[:, :3] - pv[:, :3]) ** 2, axis=1) / .004 ** 2 - 1,
                          np.sum((xx[:, 3:6] - pv[:, 3:]) ** 2, axis=1) / .008 ** 2 - 1,
                          (1 - np.sum(normq * q, axis=1) ** 2) / np.sin(np.deg2rad(.24) / 2) ** 2 - 1,
                          np.sum((xx[:, 10:13] - [0, 2, 0]) ** 2, axis=1) / .016 ** 2 - 1]
        prep_error = float(np.max(np.abs(numerical - np.asarray(prep).ravel())))
        rows.append(dict(vehicle=v, prediction=diff, task_residual_error=task_error, preparation_formula_error=prep_error,
                         initial_hard_preparation_violation=max(0., float(np.max(numerical))),
                         passed=passed and task_error < 1e-6 and prep_error < 1e-6))
        models[v] = d
    b = models['B']
    c = Joint('C', 0, b.source)
    c.build()
    cb = c.driver_map(c.warm.T / 1000)
    bb = b.driver_map(b.warm.T / 1000)
    equiv = float(np.max(np.abs(np.asarray(cb[1])[:17] - np.asarray(bb[1]))))
    init = float(np.max(np.abs(c.p.initial[:17] - b.p.initial)))
    a = models['A']
    u = ca.MX.sym('u', 4, 104)
    direction = np.sin(np.arange(416) * .7).reshape((4, 104), order='F') * .01
    task = a.driver_map(u)[4]
    derivative = ca.Function('directional', [u], [ca.jtimes(task, u, ca.DM(direction))])
    h = 1e-5
    base = a.warm.T / 1000
    finite = (np.asarray(a.driver_map(base + h * direction)[4]) - np.asarray(a.driver_map(base - h * direction)[4])) / (2 * h)
    exact = np.asarray(derivative(base))
    derivative_error = float(np.max(np.abs(finite - exact)) / max(1., np.max(np.abs(exact))))
    result = dict(passed=bool(all(r['passed'] for r in rows) and equiv < 1e-10 and init < 1e-12 and derivative_error < 2e-4),
                  archived_checks=rows, BC_zero_tail_state_error=equiv, BC_initial_error=init,
                  directional_derivative_relative_error=derivative_error, new_original_replays=0, optimizations=0)
    write(out / 'verification.json', result)
    print(json.dumps(result), flush=True)
    assert result['passed']


def finish_candidate(d, out, z, args, result):
    u = z[:d.nr * d.N].reshape((d.N, d.nr)) * 1000
    end, _, _, _, task, prep = d.trial(z)
    predicted = np.vstack([d.p.initial, np.asarray(end).T])
    gv = np.asarray(d.constraints(z)).ravel()
    violation = np.maximum.reduce([args['lbg'] - gv, gv - args['ubg'], np.zeros_like(gv)])
    bound = np.maximum.reduce([args['lbx'] - z, z - args['ubx'], np.zeros_like(z)])
    result.update(vehicle=d.v, seed=d.seed, source=str(d.source.relative_to(ROOT)), rho=float(z[-1]),
                  actual_max_task_violation=max(0., float(np.max(np.asarray(task)))),
                  max_preparation_violation=max(0., float(np.max(np.asarray(prep)))),
                  max_hard_violation=float(violation[:d.hard_count].max()),
                  max_NLP_violation=float(violation.max()), max_bound_violation=float(bound.max()))
    np.savez_compressed(out / 'candidate.npz', decision=z, driver_radps=u, predicted_control_states=predicted,
                        normalized_task_violations=np.asarray(task).ravel(), preparation_violations=np.asarray(prep).ravel())
    np.savez_compressed(out / 'initial_guess.npz', decision=args['x0'], driver_radps=d.warm, initial_state=d.p.initial)
    write(out / 'candidate.json', result)
    bounded = bool(np.isfinite(u).all() and u.min() >= -1e-9 and np.max(u - d.c.aux.wmax[:d.nr]) <= 1e-8)
    if bounded:
        summary, x = replay(d.p, u, out / 'replay', control_dt=.005)
        diff, ok = evaluate_prediction(predicted, x)
        result.update(summary=summary, prediction_comparison=diff, prediction_passed=ok,
                      public_candidate=bool(summary['passed'] and ok))
    else:
        result.update(public_candidate=False, reason='Invalid/nonfinite requested drivers, no input repair or physical replay')
    write(out / 'result.json', result)
    print(json.dumps({k: result[k] for k in ['vehicle', 'seed', 'return_status', 'rho', 'actual_max_task_violation', 'public_candidate']}), flush=True)


def solve(d, out, baseline=False):
    begin = time.monotonic()
    nlp, args = d.build()
    if baseline:
        result = dict(return_status='Embedded_B_zero_tail_reference', solver_success=None, iterations=0, elapsed_s=0.)
        z = args['x0'].copy()
        z[-1] = max(0., float(np.max(np.asarray(d.trial(z)[4]))))
    else:
        opts = {'ipopt.' + k: v for k, v in PLAN['solver'].items()}
        opts.update({'ipopt.print_level': 3, 'ipopt.bound_relax_factor': 0., 'ipopt.honor_original_bounds': 'yes',
                     'print_time': False, 'error_on_fail': False})
        solver = ca.nlpsol('joint_feasibility', 'ipopt', nlp, opts)
        solution = solver(**args)
        stats = solver.stats()
        clean = lambda x: x.tolist() if isinstance(x, np.ndarray) else (x.item() if isinstance(x, np.generic) else x)
        (out / 'solver_stats.json').write_text(json.dumps(stats, default=clean, indent=2), encoding='utf-8')
        z = np.asarray(solution['x']).ravel()
        result = dict(return_status=stats['return_status'], solver_success=bool(stats['success']),
                      iterations=int(stats['iter_count']), elapsed_s=time.monotonic() - begin)
    finish_candidate(d, out, z, args, result)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('stage', choices=['preflight', 'solve', 'baseline', 'half', 'tailoff'])
    ap.add_argument('--vehicle', choices=list('ABC'), default='A')
    ap.add_argument('--seed', type=int, choices=[0, 1], default=0)
    ap.add_argument('--source', type=Path)
    ap.add_argument('--out', type=Path, required=True)
    a = ap.parse_args()
    out = a.out.resolve()
    out.mkdir(exist_ok=False)
    manifest = dict(status='running', stage=a.stage, vehicle=a.vehicle, seed=a.seed, python=sys.version,
                    numpy=np.__version__, casadi=ca.__version__, physics_commit=subprocess.check_output(['git', 'rev-parse', 'HEAD'], cwd=REPO, text=True).strip())
    write(out / 'manifest.json', manifest)
    try:
        snapshot(out, a.source)
        if a.stage == 'preflight':
            preflight(out)
        else:
            assert read(ROOT / 'runs/joint_preparation_preflight_v1/verification.json')['passed']
            if a.stage in ['solve', 'baseline']:
                solve(Joint(a.vehicle, a.seed, a.source), out, baseline=a.stage == 'baseline')
            else:
                source = a.source.resolve()
                u = np.load(source / 'replay/commands.npz')['driver_radps']
                vehicle = 'B' if a.stage == 'tailoff' else a.vehicle
                p = Problem(vehicle, .02)
                p.plan = {'task': p.plan, 'joint': PLAN}
                if a.stage == 'tailoff':
                    u = u[:, :4]
                summary, x = replay(p, u, out / 'replay', dt=.0005, control_dt=.005)
                before = np.load(source / 'replay/control_states.npz')['states']
                diff = trajectory_difference(before, x) if a.stage == 'half' else None
                passed = bool(summary['passed'] and (a.stage == 'tailoff' or (diff['position_m'] <= .04 and diff['attitude_deg'] <= .4 and diff['body_rate_radps'] <= .15)))
                write(out / 'result.json', dict(passed=passed, summary=summary, difference=diff,
                      source=str(source.relative_to(ROOT)), source_commands_sha256=hashlib.sha256((source / 'replay/commands.npz').read_bytes()).hexdigest(),
                      interpretation='Whole-sequence fixed-main tail-off diagnostic, no braking-only causal claim' if a.stage == 'tailoff' else 'Original half-step task and numeric comparison'))
        manifest['status'] = 'completed'
    except Exception:
        manifest['status'] = 'failed'
        (out / 'error.txt').write_text(traceback.format_exc(), encoding='utf-8')
        raise
    finally:
        write(out / 'manifest.json', manifest)


if __name__ == '__main__':
    main()
