"""Independent in-flight fallback, candidate, full physical and reference equality audit."""

import pickle

import numpy as np

from tools.accept_continuous_curve import pva
from tools.accept_rolling import read, rows, sha
from tools.audit_through_chain import audit as audit_chain
from tools.audit_through_curve import verify
from tools.audit_through_fallback import compare_numeric


def audit(path, spec, role, folder, baseline):
    manifest = read(path)
    assert manifest['known_map_protocol']['through_chain_fallback'] == {'role': role}
    requests = {}
    result = audit_chain(path, spec['mission'], 'baseline' if role == 'baseline' else 'nominal',
                         expected_commits=1, captured_requests=requests)
    events = list(rows(path.with_name('events.jsonl')))
    commits = [e for e in events if e['kind'] == 'through_bundle_committed']
    armed = [e for e in events if e['kind'] == 'async_candidate_armed']
    rejections = [e for e in events if e['kind'] == 'async_rejected']
    injected = [e for e in events if e['kind'] == 'through_second_commit_denial_injected']
    assert not [e for e in events if e['kind'] == 'async_precondition_denied']
    candidate = None
    if role == 'baseline':
        assert len(requests) == len(armed) == 1 and not rejections and not injected
    else:
        assert len(requests) == 2 and len(rejections) == 1
        request, snapshot, prior, event = sorted(requests.values(), key=lambda r: r[3]['time_s'])[1]
        bundle = commits[0]['bundle']
        assert bundle['main_start_s'] < event['time_s'] < bundle['tail_start_s']
        assert request['prior_sha256'] == prior['certificate_sha256'] == \
            bundle['proofs']['main']['certificate_sha256']
        rejected = rejections[0]
        assert rejected['request_id'] == request['request_id']
        assert rejected['retained_certificate_sha256'] == request['prior_sha256']
        assert rejected['physics_steps_advanced'] > 0
        (ready,) = [e for e in events if e['kind'] == 'through_chain_tracking_ready']
        (deferred,) = [e for e in events if e['kind'] == 'through_chain_tracking_deferred']
        assert ready['time_s'] == event['time_s']
        assert 0 < ready['time_s'] - deferred['time_s'] <= \
            spec['mission']['chain_settings']['maximum_tracking_defer_s'] + 1e-10
        reply = pickle.loads((folder/'worker-reply.pkl').read_bytes())
        for key in ('request_id', 'snapshot_sha256', 'prior_sha256', 'join_s'):
            assert reply[key] == request[key]
        if role == 'reject':
            assert len(armed) == 2 and len(injected) == 1
            assert rejected['reason'] == 'INJECTED_SECOND_COMMIT_DENIAL'
            assert request['test_delay_s'] == 0. and reply['accepted']
            assert injected[0]['planning_service_wall_s'] < .1
            assert injected[0]['retained_bundle_sha256'] == bundle['certificate_sha256']
            assert injected[0]['candidate_bundle_sha256'] == reply['bundle']['certificate_sha256']
            assert rejected['time_s'] == injected[0]['time_s'] == request['join_s']
            assert rejected['physics_steps_advanced'] == \
                spec['mission']['async_settings']['lead_physics_steps']
            raw = path.parent/'async-proposals'/(request['request_id']+'.result.pkl')
            assert pickle.loads(raw.read_bytes()) == reply
            candidate = verify(snapshot, reply['bundle'], spec['mission']['certificate_settings'])
            np.testing.assert_allclose(pva(prior, request['join_s']),
                                       pva(reply['proof'], request['join_s']), atol=1e-10, rtol=0.)
            np.testing.assert_allclose(reply['bundle']['tail_controls_enu_m'][-1],
                spec['mission']['chain_settings']['stop_points_enu_m'][1], atol=1e-10, rtol=0.)
        else:
            assert role == 'late' and len(armed) == 1 and not injected
            assert rejected['reason'] == 'RESULT_DEADLINE'
            assert request['test_delay_s'] == \
                spec['mission']['async_settings']['late_worker_delay_s']
            assert reply['worker_wall_s'] >= request['test_delay_s'] >= .16
            assert not reply['accepted'] and reply['reason'] == 'WORKER_DEADLINE'
    equality = compare_numeric(path, baseline, spec['numeric_files'])
    assert sha(path.with_name('through-reference.jsonl')) == \
        sha(baseline.with_name('through-reference.jsonl'))
    return {'status': 'PASS', 'role': role, 'active_splices': 1, 'physical_status':
            manifest['status'], 'manifest': str(path), 'state_sha256': manifest['state_sha256'],
            'samples': manifest['sample_count'], 'wall_s': manifest['elapsed_wall_s'],
            'numeric_equality': equality, 'selected_reference_sha256':
            sha(path.with_name('through-reference.jsonl')), 'rejections': rejections,
            'full_flight_audit': result, 'candidate_independent_audit': candidate}
