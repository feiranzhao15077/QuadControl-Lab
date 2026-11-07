"""Bounded estimated-tracking wait never bypasses actual admission or tail ownership."""

from types import SimpleNamespace

import numpy as np
import pytest

from navigation.through_chain import ThroughChainNavigator
from navigation.through_runtime import ThroughRuntimePlan
from tests.unit.test_through_chain import leg
from tools.audit_through_chain import moving_window


def navigator():
    nav = object.__new__(ThroughChainNavigator)
    old = leg()
    nav.plan = ThroughRuntimePlan(SimpleNamespace(event=lambda e: None), old, maximum_path_m=20.)
    nav.active_splices = 1
    nav.chain_role = 'nominal'
    nav.chain_settings = {'minimum_ownership_s': .5, 'maximum_tracking_defer_s': 1.2}
    nav.chain_defer = None
    nav.async_settings = {'lead_physics_steps': 200,
                          'targets_enu_m': [[1.5, 1., 2.5], [3., 1., 2.5]]}
    nav.continuous = {'minimum_remaining_s': .5, 'maximum_lookahead_m': 3.75,
                      'maximum_velocity_error_mps': .06, 'minimum_reference_speed_mps': .02}
    nav.settings = {'settled_error_m': .03}
    nav.transaction, nav.attempted_segment = None, None
    nav.async_control_boundaries = nav.rolling_attempts = 0
    nav.active_curve_proof = old.certificate['proofs']['main']
    nav.ingested, nav.events, nav.front_calls = [], [], []
    nav.ingest = lambda *args: nav.ingested.append(args)
    nav.event = nav.events.append
    nav._binding = lambda *args: True

    def front(*args):
        nav.front_calls.append(args)
        return False

    nav._front_allows = front
    return nav


def control(nav, t, error):
    _, ref = nav.plan.at(t)
    state = SimpleNamespace(position_world_m=ref.position_ref_world_m + np.array([error, 0., 0.]),
                            velocity_world_mps=ref.velocity_ref_world_mps.copy())
    nav.control(SimpleNamespace(time_s=t, step_index=round(t*1000), dt_physics_s=.001),
                state, 'ESTIMATED')


def test_wait_preserves_owner_then_checks_real_forward_gate_exactly_once():
    nav = navigator()
    plan = nav.plan
    control(nav, 12., .031)
    control(nav, 12.01, .031)
    assert nav.attempted_segment is None and nav.rolling_attempts == 0
    assert nav.front_calls == [] and nav.transaction is None and nav.plan is plan
    control(nav, 12.02, .029)
    assert len(nav.front_calls) == 1 and nav.rolling_attempts == 1
    assert nav.events[-1]['kind'] == 'async_precondition_denied'
    assert nav.events[-1]['reason'] == 'FORWARD_PROBE'
    control(nav, 12.03, .029)
    assert len(nav.front_calls) == 1 and len(nav.ingested) == 4
    assert nav.plan is plan and nav.transaction is None
    assert [e['kind'] for e in nav.events].count('through_chain_tracking_deferred') == 1


def test_expired_wait_cannot_reopen_even_when_tracking_recovers():
    nav = navigator()
    control(nav, 12., .031)
    control(nav, 13.21, .029)
    control(nav, 13.22, .029)
    assert nav.events[-1]['kind'] == 'through_chain_defer_expired'
    assert nav.front_calls == [] and nav.rolling_attempts == 0
    assert nav.chain_defer is None and nav.attempted_segment is nav.plan.current


def test_wait_cannot_request_from_tail():
    nav = navigator()
    control(nav, 12., .031)
    control(nav, 16., .0)
    assert nav.front_calls == [] and nav.transaction is None
    assert nav.plan.phase == 'tail'


def test_original_continuous_bridge_requirement_still_fails():
    t = np.arange(0., 1.01, .01)
    speed = np.where(t <= .5, .7, .59)
    states = np.column_stack((t, speed, np.zeros((len(t), 2))))
    commits = [{'time_s': 0., 'proof': {'start_s': 0., 'duration_s': 1.}},
               {'time_s': .4, 'proof': {'start_s': .4, 'duration_s': 1.}}]
    with pytest.raises(AssertionError, match='does not bridge'):
        moving_window(states, commits)
    report = moving_window(states, commits, require_bridge=False)
    assert not report['bridges_last_commit_plus_0_3_s']
    assert report['duration_s'] == .5


def test_activation_overrun_records_total_without_changing_owner():
    nav = navigator()
    old = nav.plan
    old.goal, old.limits, old.settings = [3., 0., 2.5], {}, {}
    old.arrivals = []
    nav.settings['maximum_executed_path_m'] = 20.
    nav.sight = {'active_planning_budget_s': .1}
    rejected = []
    nav._reject = lambda step, reason, **extra: rejected.append((reason, extra))
    tx = {'through_leg': old.leg, 'service_wall_s': .097, 'monitor_wall_s': .004}
    nav._activate(SimpleNamespace(time_s=12.), None, tx, old.leg.charge,
                  old.leg.charge, 0., 0., .101)
    assert nav.plan is old and nav.active_splices == 1
    reason, timing = rejected[0]
    assert reason == 'MAIN_TAIL_ACTIVATION_SERVICE_BUDGET'
    assert timing['planning_service_wall_s'] >= .101
    assert timing['armed_service_wall_s'] == .097
    assert timing['prior_monitor_wall_s'] == .004
    assert timing['activation_preparation_wall_s'] >= 0.
    assert timing['service_budget_s'] == .1
