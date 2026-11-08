"""One frozen observed-only pillar/gate flight with independent geometric crossing audit."""

import argparse
import csv
import json
import os
import traceback
import uuid
from itertools import pairwise
from pathlib import Path

import numpy as np

from navigation.benchmark import run_scenario
from navigation.pillar_gate import make_mission
from navigation.world import World
from tools.accept_continuous_curve import audit_handoffs, cruise_holds
from tools.accept_curve_coverage import write
from tools.accept_curve_forward import audit_front
from tools.accept_rolling import read, rows, sha
from tools.accept_rolling_coverage import audit_physics, source_check
from tools.audit_curve_certificate import verify
from tools.audit_through_chain import audit_sources
from tools.audit_through_fallback import idle_front
from tools.replay_curve_latency import observed_events
from visualization.journal import source_snapshot

ROOT = Path(__file__).resolve().parents[1]
SPEC = ROOT/'configs/autonomy/pillar_gate_v1.json'


def geometry_screen(spec, protocol):
    # Test-fixture reachability only. Never expose this truth witness to the navigator.
    case = spec['case']
    world = World(case, protocol)
    assert not world.line_free(case['start_m'], case['goal_m'])
    points = spec['audit_only_geometric_witness']
    assert points[0] == case['start_m'] and points[-1] == case['goal_m']
    for a, b in pairwise(points):
        assert world.line_free(a, b), (a, b)
    assert spec['opening']['width_m'] > 2*world.inflation
    assert spec['opening']['height_m'] > 2*world.inflation
    return {'status': 'PASS', 'scope': 'TRUTH_GEOMETRY_FIXTURE_ONLY_NOT_NAVIGATION',
            'straight_route_blocked': True, 'audit_witness_feasible': True,
            'safety_radius_m': world.inflation}


def audit(path, spec):
    m = read(path)
    p = m['known_map_protocol']
    expected_case = {**spec['case'], 'id': spec['protocol_id']}
    assert p['reachable'] == [expected_case]
    assert p['pillar_gate_experiment']['input'] == 'START_AND_FINAL_GOAL_ONLY'
    physics = audit_physics(path)
    sources = audit_sources(path, m)
    assert m['continuous_audit']['minimum_surface_clearance_lower_bound_m'] >= .25
    events = list(rows(path.with_name('events.jsonl')))
    indices = {round(e['time_s']*1000) for e in events if e['kind'] == 'depth_map_update'}
    estimates = {r['sample_index']: r for r in rows(path.with_name('estimation.jsonl'))
                 if r['sample_index'] in indices}
    limits = m['protocol']['reference_limits'] | p['reference_limit_overrides']
    proofs = []
    for event, space, _, _ in observed_events(path, p):
        if event['kind'] == 'depth_map_update':
            pose = estimates[round(event['time_s']*1000)]
            assert pose['source'] == event['localization_source'] == 'ESTIMATED'
            assert pose['estimate_state'][:3] == event['position_used_enu_m']
            assert pose['estimate_state'][6:10] == event['attitude_used_wxyz']
        elif event['kind'] == 'curve_plan_committed':
            proofs.append(verify(space, event['proof'], limits))
    continuous = read(ROOT/'configs/autonomy/continuous_curve_v1.json')
    handoffs = audit_handoffs(path, continuous, m)
    handoffs.pop('latest_replacement', None)
    sight = read(ROOT/'configs/autonomy/curve_forward_v1.json') | read(
        ROOT/'configs/autonomy/curve_braking_sight_v1.json')
    sight['front']['camera']['range_m'] = spec['sensor_range_m']
    front = (audit_front(path, m, sight, 'sight_nominal') if any(
        e['kind'] == 'front_depth_gate' for e in events) else idle_front(path, m, sight))
    with path.with_name('samples.csv').open(newline='') as stream:
        states = np.array([[float(row[k]) for k in ('sim_time_s','px','py','pz','vx','vy','vz')]
                           for row in csv.DictReader(stream)])
    opening = spec['opening']
    cross = np.flatnonzero((states[:-1, 1] < opening['plane_x_m']) &
                           (states[1:, 1] >= opening['plane_x_m']))
    assert len(cross) == 1, ('Expected one forward crossing', len(cross))
    a, b = states[cross[0]], states[cross[0]+1]
    hit = a+(b-a)*((opening['plane_x_m']-a[1])/(b[1]-a[1]))
    physical_margin = p['body_envelope_radius_m']+p['minimum_surface_clearance_m']
    assert abs(hit[2]) <= opening['width_m']/2-physical_margin
    assert abs(hit[3]-2.5) <= opening['height_m']/2-physical_margin
    pillar = states[np.abs(states[:, 1]+1.) <= .35]
    assert len(pillar) and np.all(np.abs(pillar[:, 2]) >= .35+physical_margin)
    assert np.max(np.abs(pillar[:, 3]-2.5)) <= .1, 'Overflight is not a pillar bypass'
    return {'status': 'PASS', 'manifest': str(path), 'samples': m['sample_count'],
            'wall_s': m['elapsed_wall_s'], 'physics': physics, 'controller_sources': sources,
            'curve_proofs': len(proofs), 'handoffs': handoffs, 'front': front,
            'crossing': {'time_s': hit[0], 'position_m': hit[1:4].tolist(),
                         'speed_mps': float(np.linalg.norm(hit[4:]))},
            'cruise_holds': cruise_holds(m), 'metrics': m['metrics'],
            'continuous_audit': m['continuous_audit']}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output-root', type=Path, required=True)
    args = parser.parse_args()
    for key in ('OPENBLAS_NUM_THREADS','OMP_NUM_THREADS','MKL_NUM_THREADS'):
        assert os.environ.get(key) == '1'
    spec = read(SPEC)
    for name, digest in spec['dependencies'].items():
        assert sha(ROOT/name) == digest, name
    output = args.output_root/('pillar-gate-'+uuid.uuid4().hex)
    output.mkdir()
    (output/'protocol.json').write_bytes(SPEC.read_bytes())
    write(output/'source.json', source_snapshot(ROOT, output/'source.zip'))
    print(output, flush=True)
    try:
        mission = make_mission(spec)
        write(output/'geometry-screen.json', geometry_screen(spec, mission.protocol))
        try:
            run_scenario(mission.case['id'], estimated=True, mission=mission,
                         output_root=output/'flight',
                         measurement_noise=mission.protocol['measurement_noise'])
        except BaseException:
            (output/'flight-exception.txt').write_text(traceback.format_exc(), encoding='utf-8')
        (path,) = (output/'flight').glob('*/manifest.json')
        result = audit(path, spec)
    except BaseException:
        (output/'error.txt').write_text(traceback.format_exc(), encoding='utf-8')
        result = {'status': 'FAIL'}
    source_check(output)
    write(output/'result.json', result)
    print(json.dumps(result), flush=True)
    if result['status'] != 'PASS':
        raise SystemExit(1)


if __name__ == '__main__':
    main()
