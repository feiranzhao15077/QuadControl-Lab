"""Frozen fresh first-main baseline, second valid-proposal denial and real worker delay."""

import argparse
import json
import os
import pickle
import traceback
import uuid
from pathlib import Path

from navigation.benchmark import run_scenario
from navigation.through_chain_fallback import ThroughChainFallbackMission
from tools.accept_curve_coverage import write
from tools.accept_rolling import read, sha
from tools.accept_rolling_coverage import source_check
from tools.audit_through_chain_fallback import audit
from visualization.journal import source_snapshot

ROOT = Path(__file__).resolve().parents[1]
SPEC = ROOT/'configs/autonomy/through_chain_fallback_v1.json'


def make_mission(spec, role):
    folder = ROOT/'configs/autonomy'
    tier = read(folder/'curve_speed_100_sparse_original_start_v1.json')
    tier['protocol_id'] = spec['protocol_id']+'-'+role
    options = spec['mission']
    return ThroughChainFallbackMission(
        tier, {**tier['tasks'][0], 'id': 'through-chain-fallback-'+role},
        read(folder/'phase2_truth_navigation.json'), read(folder/'continuous_curve_v1.json'),
        read(folder/'curve_forward_v1.json') | read(folder/'curve_braking_sight_v1.json'),
        async_settings=options['async_settings'], through_settings=options['through_settings'],
        chain_settings=options['chain_settings'], fallback_role=role)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output-root', type=Path, required=True)
    args = parser.parse_args()
    for key in ('OPENBLAS_NUM_THREADS', 'OMP_NUM_THREADS', 'MKL_NUM_THREADS'):
        assert os.environ.get(key) == '1'
    spec = read(SPEC)
    for name, digest in spec['dependencies'].items():
        assert sha(ROOT/name) == digest, name
    output = args.output_root/('through-chain-fallback-'+uuid.uuid4().hex)
    output.mkdir()
    (output/'protocol.json').write_bytes(SPEC.read_bytes())
    write(output/'source.json', source_snapshot(ROOT, output/'source.zip'))
    print(output, flush=True)
    results, baseline = [], Path(spec['qualified_baseline']['manifest'])
    assert sha(baseline) == spec['qualified_baseline']['sha256']
    for role in spec['roles']:
        folder = output/role
        folder.mkdir()
        mission = None
        try:
            mission = make_mission(spec, role)
            try:
                run_scenario(mission.case['id'], estimated=True, mission=mission,
                             output_root=folder/'flight',
                             measurement_noise=mission.protocol['measurement_noise'])
            except BaseException:
                (folder/'flight-exception.txt').write_text(traceback.format_exc(), encoding='utf-8')
            finally:
                mission.navigator.close()
            broker = mission.navigator.broker.broker
            assert broker.future is not None and broker.future.done()
            (folder/'worker-reply.pkl').write_bytes(pickle.dumps(
                broker.future.result(timeout=0), protocol=5))
            (path,) = (folder/'flight').glob('*/manifest.json')
            result = audit(path, spec, role, folder, baseline)
            if role == 'baseline':
                baseline = path
        except BaseException:
            if mission is not None:
                mission.navigator.close()
            (folder/'error.txt').write_text(traceback.format_exc(), encoding='utf-8')
            result = {'status': 'FAIL', 'role': role}
        write(folder/'result.json', result)
        results.append(result)
        print(json.dumps({k: v for k, v in result.items() if k not in {
            'full_flight_audit', 'candidate_independent_audit', 'numeric_equality'}}), flush=True)
        if result['status'] != 'PASS':
            break
    source_check(output)
    verdict = {'status': 'PASS' if len(results) == len(spec['roles']) and all(
        r['status'] == 'PASS' for r in results) else 'FAIL', 'results': results,
        'unrun': spec['roles'][len(results):]}
    write(output/'result.json', verdict)
    if verdict['status'] != 'PASS':
        raise SystemExit(1)


if __name__ == '__main__':
    main()
