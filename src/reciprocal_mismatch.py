"""Bounded reciprocal maneuver with separate controller and physical servo models."""
from contextlib import contextmanager
from copy import deepcopy
import argparse
import hashlib
import json
import traceback
import zipfile

import numpy as np
import single_axis_dynamic as legacy
import servo_response as response
from servo_response import ROOT, read, write, snapshot, ResponseController
from single_axis_model import VectorPlant
from attitude_priority import compare_steps

ORIGINAL_REFERENCE = legacy.reference


def reference(t, task):
    position, velocity, acceleration = ORIGINAL_REFERENCE(t, task)
    return_task = dict(task, start_s=task['return_start_s'], move_duration_s=task['return_duration_s'],
                       distance_m=-task['distance_m'], altitude_m=0.)
    back = ORIGINAL_REFERENCE(t, return_task)
    return position+back[0], velocity+back[1], acceleration+back[2]


def load_plan():
    plan = response.load_plan()
    study = read(ROOT/'configs/reciprocal_mismatch_plan.json')
    plan['task'].update(study['task_changes'])
    plan.update(study_id=study['study_id'], reciprocal=study, budget=study['budget'])
    return plan


def controller_plant(plan, group):
    return VectorPlant(deepcopy(plan), group, plan['case']['known_slow'])


class SeparateController(ResponseController):
    def __init__(self, physical):
        # Only declared controller configuration and group are read. The actual
        # servo object is never passed to the controller or forecast model.
        model = controller_plant(physical.plan, physical.group)
        super().__init__(model)


@contextmanager
def installed():
    old = legacy.Controller, legacy.reference, response.reference
    legacy.Controller, legacy.reference, response.reference = SeparateController, reference, reference
    try:
        yield
    finally:
        legacy.Controller, legacy.reference, response.reference = old


def archive(out, plan):
    snapshot(out, plan)
    hashes = read(out/'input_hashes.json')
    with zipfile.ZipFile(out/'source_snapshot.zip', 'a', zipfile.ZIP_DEFLATED) as z:
        for rel in ['configs/servo_response_plan.json', 'configs/reciprocal_mismatch_plan.json']:
            z.write(ROOT/rel, rel); hashes[rel] = hashlib.sha256((ROOT/rel).read_bytes()).hexdigest()
    write(out/'input_hashes.json', hashes)


def preflight(plan, out):
    hashes = read(ROOT/'runs/servo_response_v2/input_hashes.json')
    keys = ['src/servo_response.py', 'src/attitude_priority.py', 'src/single_axis_dynamic.py',
            'src/single_axis_model.py', 'configs/single_axis_dynamic_plan.json']
    keys += [k for k in hashes if k.startswith('quadcontrol_worktree/')]
    unchanged = {k: hashlib.sha256((ROOT/k).read_bytes()).hexdigest() == hashes[k] for k in keys}
    nodes = {str(t): np.concatenate(reference(t, plan['task'])).tolist() for t in [0., 2., 5., 5.5, 8.5, 11.5]}
    expected_x = [0., 0., 2., 2., 0., 0.]
    endpoints = all(abs(v[0]-px)<1e-12 and abs(v[2]-3)<1e-12 and max(abs(a) for a in v[3:])<1e-12
                    for v, px in zip(nodes.values(), expected_x))
    derivative_error = 0.
    for t in [2.3, 3.1, 4.4, 5.8, 6.6, 7.9]:
        h = 1e-5
        p0, v0, _ = reference(t-h, plan['task']); p1, v1, _ = reference(t+h, plan['task'])
        _, v, a = reference(t, plan['task'])
        derivative_error = max(derivative_error, float(np.max(np.abs((p1-p0)/(2*h)-v))),
                               float(np.max(np.abs((v1-v0)/(2*h)-a))))
    models = []
    for spec in plan['reciprocal']['cases']:
        case = deepcopy(plan); case['case'] = spec; case['response_horizon_s'] = spec['horizon_s']
        physical = VectorPlant(case, spec['group'], spec['slow']); c = SeparateController(physical)
        models.append(dict(name=spec['name'], actual_servo=physical.servo, controller_servo=c.p.servo,
                           distinct_objects=c.p is not physical and c.p.servo is not physical.servo))
    checks = dict(unchanged=all(unchanged.values()), reference_endpoints=endpoints,
        reference_derivatives=derivative_error<1e-8, independent_models=all(m['distinct_objects'] for m in models),
        unknown_not_leaked=all(m['controller_servo']['rate_command_degps']==240 for m in models
                              if m['name'] in ['C_slow_unknown', 'C_slow_current']),
        known_slow=next(m for m in models if m['name']=='C_slow_known')['controller_servo']['rate_command_degps']==60)
    result = dict(passed=all(checks.values()), checks=checks, unchanged_hashes=unchanged,
                  reference_nodes=nodes, derivative_error=derivative_error, models=models,
                  semantics='Algebra and configuration isolation only; no full flights or repeated conservation probes')
    write(out/'preflight.json', result)
    print(json.dumps({'preflight': checks}), flush=True)
    if not result['passed']:
        raise RuntimeError('preflight failed')


def main():
    parser = argparse.ArgumentParser(); parser.add_argument('--out', required=True)
    args = parser.parse_args(); plan = load_plan()
    out = ROOT/args.out; out.mkdir(exist_ok=False); archive(out, plan)
    manifest = dict(status='running', new_physical_flights=0, max_flights=14)
    write(out/'manifest.json', manifest)
    summaries, refinement = [], {}
    try:
        preflight(plan, out)
        with installed():
            for spec in plan['reciprocal']['cases']:
                case = deepcopy(plan); case['case'] = spec; case['response_horizon_s'] = spec['horizon_s']
                name = spec['name']+'_1ms'
                s = legacy.flight(case, out/name, spec['group'], .001, spec['slow'])
                write(out/name/'case_plan.json', case)
                write(out/name/'controller_model.json', controller_plant(case, spec['group']).servo)
                summaries.append(dict(s, case=name)); manifest['new_physical_flights'] += 1
                write(out/'summaries.json', summaries); write(out/'manifest.json', manifest)
            for spec, first in zip(plan['reciprocal']['cases'], summaries.copy()):
                if not first['task_passed']:
                    refinement[spec['name']] = dict(passed=False, status='not_run', reason='common task failed')
                    continue
                case = deepcopy(plan); case['case'] = spec; case['response_horizon_s'] = spec['horizon_s']
                name = spec['name']+'_0p5ms'
                s = legacy.flight(case, out/name, spec['group'], .0005, spec['slow'])
                write(out/name/'case_plan.json', case)
                write(out/name/'controller_model.json', controller_plant(case, spec['group']).servo)
                summaries.append(dict(s, case=name)); manifest['new_physical_flights'] += 1
                refinement[spec['name']] = compare_steps(plan, out/(spec['name']+'_1ms'), out/name)
                refinement[spec['name']]['half_task_passed'] = s['task_passed']
                write(out/'summaries.json', summaries); write(out/'refinement.json', refinement)
                write(out/'manifest.json', manifest)
        manifest['status'] = 'completed'
    except Exception:
        manifest['status'] = 'failed'
        (out/'error.txt').write_text(traceback.format_exc(), encoding='utf-8')
        raise
    finally:
        write(out/'manifest.json', manifest); write(out/'refinement.json', refinement)
    print(json.dumps(manifest), flush=True)


if __name__ == '__main__':
    main()
