"""Both families keep exact proofs and refusal semantics when dispatched together."""

import copy
import time
from concurrent.futures import Future
from types import SimpleNamespace

import pytest

from navigation import async_curve_spans as spans
from navigation import through_live_worker as worker
from navigation.curve_certificate import CurveSegment
from navigation.through_curve import standard_stop_tail
from navigation.through_service import PairedServiceBroker
from tests.unit.test_through_live import solve_fixture


def test_paired_dispatch_preserves_all_eight_full_proofs(monkeypatch):
    result, request, _, space, _ = solve_fixture(monkeypatch)
    from navigation import async_curve_worker
    monkeypatch.setattr(async_curve_worker, 'restore_map', lambda data: space)
    trace = []

    class Ready:
        def __init__(self, value):
            self.value = value

        def result(self, timeout):
            trace.append('collect')
            assert timeout > 0
            return self.value

    class Pool:
        def submit(self, function, *args):
            trace.append('submit')
            return Ready(function(*args))

    certifiers = object.__new__(spans.SpanCertifiers)
    certifiers.pool = Pool()
    p = result['proof']
    main = CurveSegment(p['start_s'], p['duration_s'], p['controls_enu_m'])
    tail = standard_stop_tail(main, 3.25)
    bounds = [(q['motion_bounds'], q['brake_family_bounds'], 0.)
              for q in result['bundle']['proofs'].values()]
    paired = certifiers.proof_pair(b'fixture', (main, tail), 3.25, request['limits'], 7, 2,
                                    time.perf_counter()+2., bounds=bounds)
    assert trace[:8] == ['submit']*8 and trace[8:] == ['collect']*8
    for actual, expected in zip(paired, result['bundle']['proofs'].values(), strict=True):
        assert actual['accepted']
        assert {k: v for k, v in actual.items() if k != 'wall_s'} == \
            {k: v for k, v in expected.items() if k != 'wall_s'}


@pytest.mark.parametrize('failed', ['main', 'tail'])
def test_paired_family_refusal_never_returns_a_partial_bundle(monkeypatch, failed):
    result, request, *_ = solve_fixture(monkeypatch)
    proofs = copy.deepcopy(list(result['bundle']['proofs'].values()))
    proofs[0 if failed == 'main' else 1] = {'accepted': False, 'reason': 'UNKNOWN_VOLUME'}

    class Pair:
        def proof_pair(self, *args, **kwargs):
            return proofs

    monkeypatch.setattr(worker, '_SPANS', Pair())
    request['deadline_wall'] = time.perf_counter()+2.
    rejected = worker.solve(request, paired_spans=True)
    assert not rejected['accepted']
    assert rejected['reason'] == failed.upper()+'_PROOF_UNKNOWN_VOLUME'
    assert 'bundle' not in rejected and 'proof' not in rejected


def test_timing_broker_reuses_one_process_and_cannot_overlap_requests():
    pending = Future()
    calls = []

    class Pool:
        def submit(self, function, raw):
            calls.append((function, raw))
            return pending

    closed = []
    original = SimpleNamespace(pool=Pool(), future=None, close=lambda: closed.append(True))
    broker = PairedServiceBroker(original)
    assert broker.submit(b'observed-request') is original.future is pending
    with pytest.raises(RuntimeError, match='Only one'):
        broker.submit(b'overlap')
    pending.set_result({'accepted': False})
    assert pending.delivery_wall <= time.perf_counter()
    assert len(calls) == 1
    broker.close()
    assert closed == [True]
