"""Independently reconstruct bounded tracking eligibility from recorded estimates."""

import csv
from pathlib import Path

import numpy as np

from core.state import QuadState
from tools.accept_continuous_curve import pva
from tools.accept_rolling import rows, sha


def audit_defer(path, spec):
    events = list(rows(path.with_name('events.jsonl')))
    bundles = [e for e in events if e['kind'] == 'through_bundle_committed']
    requests = [e for e in events if e['kind'] == 'async_request']
    (deferred,) = [e for e in events if e['kind'] == 'through_chain_tracking_deferred']
    (ready,) = [e for e in events if e['kind'] == 'through_chain_tracking_ready']
    assert len(requests) == len(bundles) == 2
    assert ready['time_s'] == requests[1]['time_s']
    assert ready['first_eligible_s'] == deferred['time_s']
    assert 0 < ready['time_s'] - deferred['time_s'] <= \
        spec['chain_settings']['maximum_tracking_defer_s'] + 1e-10
    indices = set(range(round((bundles[0]['time_s'] + .5)*1000),
                        requests[1]['request_step'] + 1, 10))
    indices.update(round(e['time_s']*1000) for e in bundles)
    estimates = {r['sample_index']: r for r in rows(path.with_name('estimation.jsonl'))
                 if r['sample_index'] in indices}
    proof = bundles[0]['bundle']['proofs']['main']
    eligible, qualified = [], []
    target = np.array(spec['async_settings']['targets_enu_m'][1])

    def tracking(index, active):
        row = estimates[index]
        assert row['source'] == 'ESTIMATED'
        state = QuadState.from_vector(np.array(row['estimate_state']))
        pos, vel, _ = pva(active, index*.001)
        return (np.linalg.norm(state.position_world_m-pos) <= .03
                and np.linalg.norm(state.velocity_world_mps-vel) <= .06
                and np.linalg.norm(vel) >= .02)

    for index in sorted(indices):
        t = index*.001
        if t < bundles[0]['time_s'] + .5 or t > ready['time_s']:
            continue
        future = (index + spec['async_settings']['lead_physics_steps'])*.001
        pos, vel, _ = pva(proof, future)
        delta = target-pos
        if (proof['start_s']+proof['duration_s']-future >= .5
                and np.linalg.norm(delta) <= 3.75 and delta @ vel > 0):
            eligible.append(t)
            if tracking(index, proof):
                qualified.append(t)
    assert eligible[0] == deferred['time_s']
    assert qualified == [ready['time_s']], 'Request did not use first recovered eligible boundary'
    assert tracking(round(bundles[1]['time_s']*1000), proof)
    baseline = Path(spec['retained_baseline']['manifest'])
    assert sha(baseline) == spec['retained_baseline']['sha256']
    count = 0
    with path.with_name('samples.csv').open(newline='') as actual, \
            baseline.with_name('samples.csv').open(newline='') as old:
        for a, b in zip(csv.DictReader(actual), csv.DictReader(old), strict=False):
            if float(a['sim_time_s']) >= bundles[1]['time_s']:
                break
            assert a == b, ('Physical prefix changed before replacement', count)
            count += 1
    assert count == round(bundles[1]['time_s']*1000) - 1
    return {'status': 'PASS', 'first_eligible_s': eligible[0], 'request_s': qualified[0],
            'waiting_s': qualified[0]-eligible[0], 'precommit_numeric_rows_equal': count,
            'baseline_manifest': str(baseline), 'actual_second_join_s': bundles[1]['time_s']}
