"""Two gated original-plant replays of archived C1; no optimization."""
import os
for name in ['OMP_NUM_THREADS', 'OPENBLAS_NUM_THREADS', 'MKL_NUM_THREADS']:
    os.environ[name] = '1'
import hashlib
import json
import subprocess
import sys
import traceback
from pathlib import Path

import numpy as np
from offline_pitch_model import ROOT, REPO, read, write
from offline_pitch_run import trajectory_difference
from prespin_braking_model import Problem
from prespin_braking_run import replay, snapshot as base_snapshot
from core.dynamics import inertia_tensor_body_kgm2

PLAN = read(ROOT / 'configs/c1_attribution_plan.json')


def snapshot(out, source):
    base_snapshot(out)
    files = [Path(__file__), ROOT / 'configs/c1_attribution_plan.json',
             ROOT / 'configs/joint_preparation_plan.json', ROOT / 'src/joint_preparation.py']
    files += [source / n for n in ['result.json', 'candidate.npz', 'replay/commands.npz',
              'replay/physics.npz', 'replay/control_states.npz', 'replay/conditions.json']]
    hashes = {}
    for i, p in enumerate(files):
        data = p.read_bytes()
        (out / f'input_{i}_{p.name}').write_bytes(data)
        hashes[p.relative_to(ROOT).as_posix()] = hashlib.sha256(data).hexdigest()
    write(out / 'input_hashes.json', hashes)
    write(out / 'supplement_plan.json', PLAN)


def problem(vehicle):
    p = Problem(vehicle, .02)
    p.plan = {'task': p.plan, 'supplement': PLAN}
    return p


def main():
    out = ROOT / 'runs/c1_attribution_v1'
    out.mkdir(exist_ok=False)
    source = ROOT / PLAN['source']
    manifest = dict(status='running', date=PLAN['date'], python=sys.version, numpy=np.__version__,
                    physical_replays=0, optimizations=0,
                    physics_commit=subprocess.check_output(['git', 'rev-parse', 'HEAD'], cwd=REPO, text=True).strip())
    write(out / 'manifest.json', manifest)
    try:
        assert read(source / 'result.json')['public_candidate']
        assert read(ROOT / 'runs/joint_preparation_preflight_v1/verification.json')['passed']
        snapshot(out, source)
        u = np.load(source / 'replay/commands.npz')['driver_radps']
        assert u.shape == (104, 5) and np.isfinite(u).all() and u.min() >= 0
        on, off = problem('C'), problem('B')
        identity = dict(initial_body_and_main=np.array_equal(on.initial[:17], off.initial),
                        initial_tail_zero=bool(on.initial[17] == 0),
                        mass_equal=on.c.params.body.mass_kg == off.c.params.body.mass_kg,
                        inertia_equal=np.array_equal(inertia_tensor_body_kgm2(on.c.params), inertia_tensor_body_kgm2(off.c.params)),
                        cg_equal=np.array_equal(on.c.cg, off.c.cg),
                        rotor_positions_equal=np.array_equal(on.c.positions, off.c.positions))
        write(out / 'model_identity.json', identity)
        assert all(identity.values())
        summary, controls = replay(on, u, out / 'tail_on', dt=.0005, control_dt=.005)
        manifest['physical_replays'] += 1
        before = np.load(source / 'replay/control_states.npz')['states']
        difference = trajectory_difference(before, controls) if len(before) == len(controls) else None
        prior = np.load(source / 'replay/physics.npz')
        now = np.load(out / 'tail_on/physics.npz')
        dense_difference = None
        if len(now['time_s'][::2]) == len(prior['time_s']) and np.allclose(now['time_s'][::2], prior['time_s'], rtol=0, atol=1e-12):
            dense_difference = trajectory_difference(prior['states'], now['states'][::2])
        passed = bool(summary['passed'] and difference and difference['position_m'] <= .04
                      and difference['attitude_deg'] <= .4 and difference['body_rate_radps'] <= .15)
        result = dict(source=PLAN['source'], half_passed=passed, half_summary=summary,
                      control_time_difference=difference, common_1ms_difference=dense_difference,
                      tailoff_executed=False, model_identity=identity)
        write(out / 'half_gate.json', result)
        print(json.dumps({'half_passed': passed, 'hold': summary.get('hold'), 'difference': difference}), flush=True)
        if passed:
            off_summary, _ = replay(off, u[:, :4], out / 'tail_off', dt=.0005, control_dt=.005)
            manifest['physical_replays'] += 1
            requested_on = np.load(out / 'tail_on/commands.npz')['driver_radps']
            requested_off = np.load(out / 'tail_off/commands.npz')['driver_radps']
            identity['main_commands_identical'] = bool(np.array_equal(requested_on[:, :4], requested_off[:, :4])
                                                       and np.array_equal(requested_on, u))
            identity['off_tail_commands_zero'] = bool(np.all(requested_off[:, 4] == 0))
            assert identity['main_commands_identical'] and identity['off_tail_commands_zero']
            result.update(tailoff_executed=True, off_summary=off_summary)
            print(json.dumps({'tailoff_passed': off_summary['passed'], 'checks': off_summary['checks']}), flush=True)
        result.update(physical_replays=manifest['physical_replays'], optimizations=0)
        write(out / 'result.json', result)
        manifest['status'] = 'completed'
    except Exception:
        manifest['status'] = 'failed'
        (out / 'error.txt').write_text(traceback.format_exc(), encoding='utf-8')
        raise
    finally:
        write(out / 'manifest.json', manifest)


if __name__ == '__main__':
    main()
