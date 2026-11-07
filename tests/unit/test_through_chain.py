"""Retired whole-tail accounting and active reference/certificate dispatch."""

from types import SimpleNamespace

import numpy as np
import pytest

from controllers.reference import PositionReference
from navigation.curve_certificate import CurveSegment
from navigation.through_chain import ThroughChainNavigator, replacement_account
from navigation.through_curve import certify_through_and_tail, make_through_curve
from navigation.through_runtime import ThroughRuntimePlan, VerifiedThroughLeg
from tools.accept_rolling import read
from tools.accept_through_curve_component import SPEC, fixture
from tools.audit_curve_certificate import restrict_matrix


def leg():
    import time

    spec = read(SPEC)
    space = fixture(spec)
    ref = PositionReference(np.array([0., 0., 2.5]), 0., np.array([.4, 0., 0.]), np.zeros(3))
    curve = make_through_curve(ref, 10., [1.5, 1., 2.5], 5., [.25, .25, 0.])
    settings = spec["settings"]
    c = certify_through_and_tail(space, curve, stop_s=3.25, limits=settings["limits"], depth=7,
                                 split_depth=2, deadline=time.perf_counter()+2., tracking_budget=.1,
                                 stop_distance=2.05)
    return VerifiedThroughLeg.from_certificate(space, c, settings)


@pytest.mark.parametrize("time_s", [12., 16.])
def test_replace_whole_main_tail_keeps_only_executed_prefix(time_s):
    old = leg()
    plan = ThroughRuntimePlan(SimpleNamespace(event=lambda e: None), old,
                              maximum_path_m=20., historical_charge_m=2.)
    previous, _ = plan.at(time_s)
    retired, prefix, budget = replacement_account(plan, previous, time_s, plan.total_charge, 3.)
    current = old.main if time_s < old.main.end_s else old.tail
    u = (time_s-current.start_s)/current.duration_s
    controls = restrict_matrix(5, 0., u) @ current.controls
    expected = np.linalg.norm(np.diff(controls, axis=0), axis=1).sum()
    if current is old.tail:
        expected += np.linalg.norm(np.diff(old.main.controls, axis=0), axis=1).sum()
    assert abs(prefix - expected) < 1e-12
    assert retired == old.charge and abs(budget - (2.+expected+3.)) < 1e-12
    if current is old.main:
        wrong = plan.total_charge - np.linalg.norm(np.diff(current.controls, axis=0), axis=1).sum()
        wrong += prefix + 3.
        assert wrong > budget + .1
        assert budget <= (budget + wrong)/2 < wrong  # original cap need not be relaxed


def test_corrupt_budget_or_current_binding_fails_before_replacement():
    old = leg()
    plan = ThroughRuntimePlan(SimpleNamespace(event=lambda e: None), old, maximum_path_m=20.)
    current, _ = plan.at(12.)
    with pytest.raises(ValueError, match="budget"):
        replacement_account(plan, current, 12., plan.total_charge+.01, 2.)
    with pytest.raises(ValueError, match="binding"):
        replacement_account(plan, object(), 12., plan.total_charge, 2.)


@pytest.mark.parametrize("role,phase,requests", [("baseline", "main", 0),
                                               ("nominal", "tail", 0),
                                               ("nominal", "main", 1)])
def test_only_eligible_active_main_can_request_one_following_segment(role, phase, requests):
    nav = object.__new__(ThroughChainNavigator)
    old = leg()
    nav.plan = ThroughRuntimePlan(SimpleNamespace(event=lambda e: None), old, maximum_path_m=20.)
    nav.active_splices = 1
    nav.chain_role, nav.chain_settings = role, {"minimum_ownership_s": .5}
    nav.async_settings = {"lead_physics_steps": 200,
                          "targets_enu_m": [[1.5, 1., 2.5], [3., 1., 2.5]]}
    nav.continuous = {"minimum_remaining_s": .5, "maximum_lookahead_m": 3.75}
    nav.transaction, nav.attempted_segment = None, None
    nav.chain_defer = None
    nav.async_control_boundaries = nav.rolling_attempts = 0
    nav.ingest = lambda *args: None
    nav.event = lambda event: None
    submitted = []
    nav._submit = lambda *args: submitted.append(args)
    t = 12. if phase == "main" else 16.
    nav.control(SimpleNamespace(time_s=t, step_index=round(t*1000), dt_physics_s=.001),
                None, "ESTIMATED")
    assert len(submitted) == requests


def test_initial_zero_terminal_plan_accounting_is_unchanged():
    old = CurveSegment(0., 5., np.column_stack((np.linspace(0., 1., 6), np.zeros(6),
                                               np.full(6, 2.5))))
    retired, prefix, budget = replacement_account(SimpleNamespace(), old, 2., 4., 3.)
    assert retired == 1. and abs(prefix-.4) < 1e-12 and abs(budget-6.4) < 1e-12


def test_real_composition_reuses_single_broker_and_preserves_original_goal(monkeypatch):
    from navigation import through_live
    from tools.accept_through_chain import SPEC as CHAIN_SPEC
    from tools.accept_through_chain import make_mission

    brokers = []

    class Broker:
        def __init__(self, **kwargs):
            brokers.append(self)

        def close(self):
            pass

    monkeypatch.setattr(through_live, "ThroughProposalProcess", Broker)
    mission = make_mission(read(CHAIN_SPEC), "baseline")
    assert len(brokers) == 1 and mission.navigator.broker is brokers[0]
    assert mission.case["goal_m"] == [3., 0., 2.5]
    assert mission.navigator.chain_role == "baseline"
    assert mission.navigator.async_settings["targets_enu_m"] == [[4., -1., 2.5], [5.5, .5, 2.5]]
    mission.navigator.close()
