"""Replay past estimated observations for bounded defer; no flight or realtime claim."""

import argparse
import hashlib
import pickle
import time
import uuid
from pathlib import Path

import numpy as np

from core.contracts.depth_measurement import DepthFrame
from core.state import QuadState
from navigation import through_live_worker as worker
from navigation.async_curve_worker import capture_map, restore_map
from navigation.curve_certificate import CurveSegment
from navigation.curve_runway_limited import split_runway_proof
from tools.accept_continuous_curve import minimum_reference_speed
from tools.accept_curve_coverage import write
from tools.accept_rolling import read, rows, sha
from tools.audit_through_curve import verify
from visualization.journal import source_snapshot

ROOT = Path(__file__).resolve().parents[1]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--manifest', type=Path, required=True)
    parser.add_argument('--output-root', type=Path, required=True)
    args = parser.parse_args()
    path = args.manifest
    output = args.output_root / ('through-defer-screen-' + uuid.uuid4().hex)
    output.mkdir()
    spec = read(ROOT / 'configs/autonomy/through_chain_v1.json')
    manifest = read(path)
    events = list(rows(path.with_name('events.jsonl')))
    initial = next(e for e in events if e['kind'] == 'async_request')
    request_path = path.parent / 'async-proposals' / initial['request_file']
    original = pickle.loads(request_path.read_bytes())
    assert sha(request_path) == initial['request_sha256']
    space = restore_map(original['map_bytes'])
    committed = next(e for e in events if e['kind'] == 'through_bundle_committed')
    proof = committed['bundle']['proofs']['main']
    curve = CurveSegment(proof['start_s'], proof['duration_s'], proof['controls_enu_m'])
    estimates = {r['sample_index']: r for r in rows(path.with_name('estimation.jsonl'))
                 if initial['request_step'] <= r['sample_index'] <= round(curve.end_s * 1000)}
    packets = {p['sequence']: p for p in rows(path.with_name('depth.jsonl'))}
    target = np.array(spec['async_settings']['targets_enu_m'][1])
    trace, first, ready = [], None, None
    for index, row in sorted(estimates.items()):
        t = index * .001
        if index % 10 or t < curve.start_s + .5 or curve.end_s - (t+.2) < .5:
            continue
        ref, future = curve.evaluate(t), curve.evaluate(t+.2)
        delta = target - future.position_ref_world_m
        if np.linalg.norm(delta) > 3.75 or delta @ future.velocity_ref_world_mps <= 0:
            continue
        if first is None:
            first = t
        state = QuadState.from_vector(np.array(row['estimate_state']))
        pos = float(np.linalg.norm(state.position_world_m - ref.position_ref_world_m))
        vel = float(np.linalg.norm(state.velocity_world_mps - ref.velocity_ref_world_mps))
        trace.append({'time_s': t, 'position_error_m': pos, 'velocity_error_mps': vel})
        if t - first > 1.2 + 1e-10:
            break
        if pos <= .03 and vel <= .06 and np.linalg.norm(ref.velocity_ref_world_mps) >= .02:
            ready = (t, state)
            break
    protocol = {'scope': 'HISTORICAL_ESTIMATED_MAP_ONLY_NOT_FLIGHT_OR_REALTIME',
                'manifest': str(path), 'maximum_defer_s': 1.2, 'diagnostic_budget_s': 2.,
                'target': target.tolist(), 'front_gate': 'NOT_EXECUTED_BY_THIS_SCREEN',
                'inputs': {str(p): sha(p) for p in [path, request_path, *[
                        path.with_name(n) for n in ('events.jsonl', 'estimation.jsonl',
                                                   'depth.jsonl')]]}}
    write(output / 'protocol.json', protocol)
    write(output / 'source.json', source_snapshot(ROOT, output / 'source.zip'))
    write(output / 'tracking-trace.json', trace)
    assert ready is not None, 'No tracking recovery within declared bound'
    t, state = ready
    for event in events:
        if not initial['time_s'] < event.get('time_s', -1) <= t:
            continue
        if event['kind'] == 'depth_map_update':
            packet = DepthFrame(**packets[event['frame_sequence']])
            pose = estimates[packet.sample_index]
            assert pose['source'] == event['localization_source'] == 'ESTIMATED'
            observed = QuadState.from_vector(np.array(pose['estimate_state']))
            assert np.array_equal(observed.position_world_m, event['position_used_enu_m'])
            space.update(packet, observed, 'ESTIMATED')
        elif event['kind'] == 'curve_plan_committed':
            assert event.get('async'), 'Unexpected intervening initial plan'
            space.spheres.append((np.array(event['proof']['controls_enu_m'][-1]), space.radius))
    data = capture_map(space, manifest['known_map_protocol'])
    request = {**original, 'request_id': uuid.uuid4().hex, 'map_bytes': data,
               'snapshot_sha256': hashlib.sha256(data).hexdigest(),
               'estimated_state': state.as_vector().tolist(), 'estimated_time_s': t,
               'map_revision': space.revision,
               'frame_sequences': [v.packet.sequence for v in space.evidence_views],
               'prior_sha256': proof['certificate_sha256'], 'join_s': t+.2,
               'previous': {'start_s': curve.start_s, 'duration_s': curve.duration_s,
                            'controls': curve.controls}, 'target': target.tolist(),
               'terminal_velocity_mps': spec['through_settings']['terminal_velocity_mps'],
               'test_delay_s': 0., 'deadline_wall': time.perf_counter()+2.}
    (output / 'request.pkl').write_bytes(pickle.dumps(request, protocol=5))

    class Serial:
        def proof(self, data, *arguments, **kwargs):
            return split_runway_proof(restore_map(data), *arguments)

    worker._SPANS = Serial()
    result = worker.solve(request)
    write(output / 'worker-result.json', result)
    report = {'status': 'DESIGN_SCREEN_ONLY', 'first_eligible_s': first, 'ready_s': t,
              'join_s': t+.2, 'accepted': result['accepted'], 'reason': result['reason'],
              'prior_minimum_reference_speed_mps': minimum_reference_speed(proof, t+.2)}
    if result['accepted']:
        verify(space, result['bundle'], spec['certificate_settings'])
        report['new_main_minimum_reference_speed_mps'] = minimum_reference_speed(
            result['proof'], result['bundle']['tail_start_s'])
        report['main_duration_s'] = result['proof']['duration_s']
    write(output / 'result.json', report)
    print(output, flush=True)
    print(report, flush=True)


if __name__ == '__main__':
    main()
