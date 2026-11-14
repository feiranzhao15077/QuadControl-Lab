"""Declare and execute six full inversion/reverse flights, using frozen physics."""
import os
for name in ['OMP_NUM_THREADS', 'OPENBLAS_NUM_THREADS', 'MKL_NUM_THREADS']:
    os.environ[name] = '1'
from copy import deepcopy
import hashlib
import json
from pathlib import Path
import subprocess
import sys

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
REPO = ROOT / 'quadcontrol_worktree'
sys.path.insert(0, str(REPO))
from core.params import ParamLoader
from core.dynamics import inertia_tensor_body_kgm2
from experiments.tail_auxiliary.geometry_study import vehicle_factory
from experiments.tail_auxiliary.maneuver_baseline import phase_reference
from experiments.tail_auxiliary.midpoint_response import MidpointPlant, PredictiveRateController
from experiments.tail_auxiliary.response_power import main as original_main


def read(p):
    return json.loads(p.read_text(encoding='utf-8'))


def write(p, value):
    p.write_text(json.dumps(value, ensure_ascii=False, indent=2, allow_nan=False), encoding='utf-8')


def protocol(plan):
    source = read(ROOT / plan['source_protocol'])
    # Preserve only current model descriptions; avoid stale previous motion labels.
    keys = ['baseline_protocol', 'mass_assumptions', 'physical', 'source_classification',
            'tail_kT_derivation', 'momentum', 'inertia_policy', 'power_model',
            'rotor_inertia_range_basis', 'sources', 'excluded', 'integration_scheme']
    p = {k: deepcopy(source[k]) for k in keys}
    p['protocol_id'] = plan['protocol_id']
    p['study_plan'] = plan
    p['validation'] = {k: plan['acceptance'][k] for k in
                       ['dt_position_m', 'dt_attitude_deg', 'dt_rate_radps', 'power_slack_W']}
    p['mass_assumptions'].pop('no_total_battery_power_cap_available', None)
    p['mass_assumptions']['power_budget_note'] = '300W is a research assumption, not a measured battery limit'
    b = p['baseline_protocol']
    timing = plan['timing_assumption']
    for k in ['prehover_s', 'boost_s', 'boost_velocity_mps', 'inverted_dwell_s',
              'recovery_s', 'initial_altitude_m', 'control_dt_s']:
        b[k] = timing[k]
    b.update(protocol_id=plan['protocol_id'], scope=plan['scope'],
             maneuver_axis='world +y to180deg, then -y to0deg; dynamic inverted dwell',
             flip_s=timing['out_s'],
             source_commit=plan['physics_commit'])
    b['acceptance'] = {k: plan['acceptance'][k] for k in b['acceptance']}
    motion = dict(kind='inverted_reverse', level='nominal', direction=1,
                  axis_world=[0, 1, 0], require_brake_hold=False,
                  segments=[dict(phase='flip_to_inverted', duration_s=timing['out_s'], target_deg=180),
                            dict(phase='inverted_dwell', duration_s=timing['inverted_dwell_s'], target_deg=180),
                            dict(phase='flip_to_upright', duration_s=timing['return_s'], target_deg=0)],
                  acceptance=dict(tracking_error_deg=10., rate_error_radps=1.5, brake_rate_radps=1.))
    b['duration_s'] = round(timing['prehover_s'] + timing['boost_s'] + timing['recovery_s']
                            + sum(s['duration_s'] for s in motion['segments']), 10)
    p['cases'] = [dict(id='inverted_reverse_' + name, vehicle=name[0], motion=deepcopy(motion),
                       physics_dt_s=plan['runs']['physics_dt_s'][name.split('_')[1]])
                  for name in plan['runs']['order']]
    return p


def preflight(p, plan, out):
    out.mkdir(exist_ok=False)
    actual_commit = subprocess.check_output(['git', 'rev-parse', 'HEAD'], cwd=REPO, text=True).strip()
    files = [Path(__file__), ROOT / 'configs/full_inversion_plan.json',
             ROOT / plan['source_protocol'], ROOT / plan['source_params'], REPO / 'configs/quad_params.yaml']
    write(out / 'input_hashes.json', {str(f.relative_to(ROOT)): hashlib.sha256(f.read_bytes()).hexdigest() for f in files})
    (out / 'runner_snapshot.py').write_bytes(Path(__file__).read_bytes())
    write(out / 'protocol.json', p)
    cfg = p['baseline_protocol'] | p['cases'][0]
    samples = [dict(time_s=t, phase=phase_reference(t, cfg)[0],
                    angle_deg=float(np.rad2deg(phase_reference(t, cfg)[1])),
                    rate_radps=float(phase_reference(t, cfg)[2]),
                    accel_radps2=float(phase_reference(t, cfg)[3]))
               for t in [0., 1., 2.5, 2.825, 3.15, 3.225, 3.3, 3.625, 3.95, 15.95]]
    base = ParamLoader().load(ROOT / plan['source_params'])
    vehicles = [vehicle_factory(base, p, dict(vehicle=v), p['physical']) for v in 'ABC']
    b, c = vehicles[1], vehicles[2]
    checks = dict(frozen_commit=actual_commit == plan['physics_commit'],
                  frozen_params=(ROOT / plan['source_params']).read_bytes() == (REPO / 'configs/quad_params.yaml').read_bytes(),
                  durations=abs(cfg['duration_s'] - 15.95) < 1e-10,
                  endpoints=np.allclose([samples[i]['angle_deg'] for i in [2, 4, 6, 8]], [0, 180, 180, 0]),
                  directions=samples[3]['rate_radps'] > 0 and samples[7]['rate_radps'] < 0,
                  inverted_dwell=samples[5]['phase'] == 'inverted_dwell' and samples[5]['rate_radps'] == 0,
                  B_C_same_mass=b[0].body.mass_kg == c[0].body.mass_kg,
                  B_C_same_cg=np.array_equal(b[1], c[1]),
                  B_C_same_inertia=np.array_equal(inertia_tensor_body_kgm2(b[0]), inertia_tensor_body_kgm2(c[0])),
                  B_C_same_main_positions=np.array_equal(b[2], c[2]))
    write(out / 'verification.json', dict(passed=all(checks.values()), checks=checks, references=samples,
          mass_kg={v: x[0].body.mass_kg for v, x in zip('ABC', vehicles)},
          inertia_kgm2={v: inertia_tensor_body_kgm2(x[0]).tolist() for v, x in zip('ABC', vehicles)},
          gravity_mps2=base.environment.gravity_mps2))
    if not all(checks.values()):
        raise RuntimeError('Preflight failed; archived without running physics')


def main():
    plan = read(ROOT / 'configs/full_inversion_plan.json')
    p = protocol(plan)
    preflight(p, plan, ROOT / 'runs/full_inversion_preflight_v1')
    cfg_path = ROOT / 'configs/full_inversion_baseline.json'
    with cfg_path.open('x', encoding='utf-8') as f:
        json.dump(p, f, ensure_ascii=False, indent=2, allow_nan=False)
    sys.argv = [sys.argv[0], '--protocol', str(cfg_path), '--out', str(ROOT / 'runs/full_inversion_baseline_v1')]
    original_main(MidpointPlant, PredictiveRateController, vehicle_factory)


if __name__ == '__main__':
    main()
