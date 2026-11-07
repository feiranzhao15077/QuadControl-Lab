"""Bounded offline stage timing on saved observed requests; never a flight qualification."""

import argparse
import cProfile
import json
import pickle
import pstats
import time
import uuid
from pathlib import Path
from types import SimpleNamespace

from navigation import through_live_worker as worker
from navigation.async_curve_worker import capture_map, restore_map, seal_protocol
from navigation.through_live import WorkerAdmittedLeg
from navigation.through_runtime import ThroughRuntimePlan
from tools.accept_curve_coverage import write
from tools.accept_rolling import read, sha
from tools.audit_async_curve import equal_snapshot
from visualization.journal import source_snapshot

ROOT = Path(__file__).resolve().parents[1]


def measured_solve(raw, paired=False):
    began = time.perf_counter()
    timings = {}
    original = {name: getattr(worker, name) for name in ('restore_map', 'plan_path')}
    spans = worker._SPANS

    def measured(name):
        def call(*args, **kwargs):
            start = time.perf_counter()
            try:
                return original[name](*args, **kwargs)
            finally:
                timings[name] = timings.get(name, 0.) + time.perf_counter()-start
        return call

    class Spans:
        def proof(self, *args, **kwargs):
            start = time.perf_counter()
            result = spans.proof(*args, **kwargs)
            timings.setdefault('proof_rounds_s', []).append(time.perf_counter()-start)
            return result

        def proof_pair(self, *args, **kwargs):
            start = time.perf_counter()
            result = spans.proof_pair(*args, **kwargs)
            timings['proof_rounds_s'] = [time.perf_counter()-start]
            return result

    try:
        for name in original:
            setattr(worker, name, measured(name))
        worker._SPANS = Spans()
        result = worker.solve(pickle.loads(raw), paired_spans=paired)
    finally:
        worker._SPANS = spans
        for name, function in original.items():
            setattr(worker, name, function)
    return result, {'child_enter_wall': began, 'child_exit_wall': time.perf_counter(), **timings}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--request', type=Path, required=True)
    parser.add_argument('--output-root', type=Path, required=True)
    parser.add_argument('--compare-paired', action='store_true')
    parser.add_argument('--leg-index', type=int, choices=(0, 1), default=0)
    args = parser.parse_args()
    output = args.output_root / ('through-service-profile-' + uuid.uuid4().hex)
    output.mkdir()
    print(output, flush=True)
    original = pickle.loads(args.request.read_bytes())
    document = pickle.loads(original['map_bytes'])
    space = restore_map(original['map_bytes'])
    # Pickle memo/alias layout need not survive a deserialize/serialize roundtrip.
    # Compare the actual observed contents; keep the original sealed input below.
    equal_snapshot(space, restore_map(capture_map(space, document['protocol'])))
    spec = read(ROOT / 'configs/autonomy/through_chain_v2.json')
    settings = {**spec['through_settings'], 'expected_stop_enu_m':
                spec['chain_settings']['stop_points_enu_m'][args.leg_index]}
    write(output/'protocol.json', {'scope': 'OFFLINE_STAGE_TIMING_NOT_FLIGHT_OR_REALTIME',
                                  'request': str(args.request), 'request_sha256': sha(args.request),
                                  'modes': [False, True]*3 if args.compare_paired else [False]*3,
                                  'diagnostic_deadline_s': 2.})
    write(output/'source.json', source_snapshot(ROOT, output/'source.zip'))
    broker = worker.ThroughProposalProcess(warm_protocol=seal_protocol(document['protocol']),
                                           terminal_velocity=settings['terminal_velocity_mps'])
    results = []
    try:
        for index, paired in enumerate([False, True]*3 if args.compare_paired else [False]*3):
            stages = {'paired': paired}

            def measured(name, function, stages=stages):
                began = time.perf_counter()
                value = function()
                stages[name] = time.perf_counter()-began
                return value

            began = time.perf_counter()
            measured('capture_map_s', lambda: capture_map(space, document['protocol']))
            request = {**original, 'deadline_wall': began+2., 'test_delay_s': 0.}
            raw = measured('request_pickle_s', lambda r=request: pickle.dumps(r, protocol=5))
            measured('request_write_s', lambda i=index, r=raw:
                     (output/f'{i}.request.pkl').write_bytes(r))
            submitted = time.perf_counter()
            result, child = broker.pool.submit(measured_solve, raw, paired).result(timeout=5)
            received = time.perf_counter()
            (output/f'{index}.result.pkl').write_bytes(pickle.dumps(result, protocol=5))
            assert result['accepted'], result
            stages.update(child)
            stages['dispatch_to_child_s'] = child['child_enter_wall']-submitted
            stages['child_to_parent_s'] = received-child['child_exit_wall']
            stages['worker_s'] = result['worker_wall_s']
            leg = measured('parent_admission_s', lambda r=result, q=request:
                           WorkerAdmittedLeg.admit(r['bundle'], q, settings, space))
            measured('runtime_construction_s', lambda leg=leg: ThroughRuntimePlan(
                SimpleNamespace(event=lambda e: None), leg, maximum_path_m=200.))
            stages['offline_total_s'] = time.perf_counter()-began
            stages['certificate_sha256'] = result['bundle']['certificate_sha256']
            results.append(stages)
        assert len({r['certificate_sha256'] for r in results}) == 1
        profiler = cProfile.Profile()
        profiler.runcall(WorkerAdmittedLeg.admit, result['bundle'], request, settings, space)
        profiler.dump_stats(str(output/'admission.prof'))
        with (output/'admission-profile.txt').open('w', encoding='utf-8') as stream:
            pstats.Stats(profiler, stream=stream).sort_stats('cumulative').print_stats(25)
    finally:
        broker.close()
    report = {'status': 'DIAGNOSTIC_ONLY', 'map_bytes': len(original['map_bytes']),
              'trials': results}
    write(output/'result.json', report)
    print(output, flush=True)
    print(json.dumps(report), flush=True)


if __name__ == '__main__':
    main()
