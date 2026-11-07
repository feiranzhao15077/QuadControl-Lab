"""Owner-time dispatch and original fault policy; no simulated flight claims."""

from types import SimpleNamespace

import numpy as np
import pytest

from controllers.reference import PositionReference
from navigation.mission import MissionTerminated, StopSegment
from navigation.online import NavigationRejected
from navigation.through_curve import make_through_curve
from navigation.through_runtime import (
    ThroughRuntimeCoordinator,
    ThroughRuntimePlan,
    VerifiedThroughLeg,
)
from tools.accept_rolling import read
from tools.accept_through_curve_component import SPEC, certify, fixture
from tools.audit_curve_certificate import restrict_matrix


def leg_from_curve(curve):
    spec = read(SPEC)
    space = fixture(spec)
    result = certify(space, curve, spec)
    assert result["accepted"], result["reason"]
    return VerifiedThroughLeg.from_certificate(space, result, spec["settings"])


def setup():
    reference = PositionReference(np.array([0., 0., 2.5]), 0.,
                                  np.array([.4, 0., 0.]), np.zeros(3))
    leg = leg_from_curve(make_through_curve(reference, 10., [1.5, 1., 2.5], 5., [.25, .25, 0.]))
    events = []
    nav = SimpleNamespace(source="ESTIMATED", event=events.append, pending=None,
                          settings={"settled_error_m": .1})
    wall = [100.]
    plan = ThroughRuntimePlan(nav, leg, maximum_path_m=20., clock=lambda: wall[0])
    nav.plan = plan
    return plan, nav, events, wall


def suffix(plan, t, *, target=None):
    _, prior = plan.sample(t)
    end = prior.evaluate(prior.end_s)
    curve = make_through_curve(prior.evaluate(t), t,
                               prior.end_m if target is None else target,
                               prior.end_s - t if target is None else 12.,
                               end.velocity_ref_world_mps if target is None else [.25, 0., 0.],
                               end.acceleration_ref_world_mps2 if target is None else [0., 0., 0.])
    return leg_from_curve(curve)


def arm(plan, leg, t=10.):
    return plan.arm(t, leg, request_started_wall=99.99, service_budget_s=.1)


def test_exact_boundary_switches_both_reference_and_proof_then_holds_only_at_rest():
    plan, nav, events, _ = setup()
    main, tail = plan.leg.main, plan.leg.tail
    for t, phase, segment in ((main.end_s - .001, "main", main),
                              (main.end_s, "tail", tail),
                              (tail.end_s - .001, "tail", tail)):
        chosen, _ = plan.at(t)
        assert chosen is segment and plan.phase == phase
        assert nav.active_curve_proof is plan.leg.certificate["proofs"][phase]
    chosen, ref = plan.at(tail.end_s)
    assert chosen.phase == "HOVER" and plan.phase == "hold"
    np.testing.assert_allclose(ref.position_ref_world_m, tail.end_m, atol=0.)
    np.testing.assert_allclose(ref.velocity_ref_world_mps, 0., atol=0.)
    assert [e["phase"] for e in events if e["kind"] == "through_reference_transition"] \
        == ["main", "tail", "hold"]
    assert not np.array_equal(main.end_m, tail.end_m)


@pytest.mark.parametrize("reason", ["rejected", "late", "missed_start"])
def test_failed_replacement_preserves_the_entire_original_reference(reason):
    plan, _, events, wall = setup()
    original = plan.leg
    new = suffix(plan, 12.)
    if reason == "late":
        wall[0] = 100.2
        assert not arm(plan, new)
    else:
        assert arm(plan, new)
        if reason == "rejected":
            plan.cancel(10., "INJECTED_ADMISSION_DENIAL")
        else:
            plan.at(12.001)
    begin = 12.001 if reason == "missed_start" else 10.
    for t in np.arange(begin, original.tail.end_s + .02, .001):
        phase, prior = plan.sample(float(t))
        chosen, ref = plan.at(float(t))
        assert plan.leg is original and chosen is plan.current
        assert phase == plan.phase
        expected = prior.evaluate(t)
        for field in ("position_ref_world_m", "velocity_ref_world_mps",
                      "acceleration_ref_world_mps2"):
            np.testing.assert_array_equal(getattr(ref, field), getattr(expected, field))
    assert plan.pending is None
    assert not [e for e in events if e["kind"] == "through_replacement_committed"]


@pytest.mark.parametrize("t", [12., 16.])
def test_successful_future_cutover_preserves_pva_and_charges_main_tail_prefix_once(t):
    plan, _, events, wall = setup()
    original = plan.leg
    new = suffix(plan, t)
    _, old = plan.sample(t)
    expected = old.evaluate(t)
    assert arm(plan, new)
    # Intentional wall time waiting for a future physics join is not service CPU.
    wall[0] += 2.
    segment, actual = plan.at(t)
    assert plan.leg is new and segment is new.main
    for field in ("position_ref_world_m", "velocity_ref_world_mps",
                  "acceleration_ref_world_mps2"):
        np.testing.assert_allclose(getattr(actual, field), getattr(expected, field), atol=1e-13)
    curve = original.main if t < original.main.end_s else original.tail
    points = restrict_matrix(5, 0., (t - curve.start_s) / curve.duration_s) @ curve.controls
    prefix = np.linalg.norm(np.diff(points, axis=0), axis=1).sum()
    if curve is original.tail:
        prefix += np.linalg.norm(np.diff(original.main.controls, axis=0), axis=1).sum()
    assert abs(plan.total_charge - (prefix + new.charge)) < 1e-12
    assert len([e for e in events if e["kind"] == "through_replacement_committed"]) == 1


def test_replacement_must_fit_whole_task_budget_and_measured_service_cost():
    plan, _, events, _ = setup()
    original = plan.leg
    plan.maximum_path_m = plan.total_charge + .01
    longer = suffix(plan, 12., target=[6., 0., 2.5])
    assert arm(plan, longer)
    plan.at(12.)
    assert plan.leg is original and events[-1]["reason"] == "PATH_BUDGET"
    assert arm(plan, suffix(plan, 13.), t=12.)
    plan.pending["monitor_s"] = .1
    plan.at(12.01)
    assert plan.leg is original and events[-1]["reason"] == "SERVICE_DEADLINE"


@pytest.mark.parametrize("t", [12., 15., 16., 18.25])
def test_original_fault_guard_binds_active_main_tail_or_rest_and_finishes_policy(t):
    plan, nav, events, _ = setup()
    settings = {"stop_duration_s": 3.25, "stop_speed_mps": .02,
                "stop_hold_s": .1, "stop_dwell_s": .02, "stop_deadline_s": 6.}
    c = ThroughRuntimeCoordinator(nav, settings, plan.leg.main.start_m.copy(), 0.)
    c.segment = None
    c.state, c.cruising = "NAVIGATE", True
    _, reference = plan.at(t)
    state = SimpleNamespace(position_world_m=reference.position_ref_world_m,
                            velocity_world_mps=reference.velocity_ref_world_mps)
    c.event = events.append
    c.begin_stop(SimpleNamespace(time_s=t, step_index=round(t * 1000)), state, "DEPTH_STALE")
    expected = StopSegment.from_reference(t, 3.25, reference)
    np.testing.assert_array_equal(c.segment.points, expected.points)
    assert c.failure["policy"] == "CERTIFIED_STOP_HOVER_THEN_TERMINATE"
    assert c.failure["source"] == "ESTIMATED" and c.state == "HOVER"
    if t < plan.leg.tail.end_s:
        key = "main" if t < plan.leg.main.end_s else "tail"
        assert c.failure["curve_certificate_sha256"] == \
            plan.leg.certificate["proofs"][key]["certificate_sha256"]
    resting = SimpleNamespace(position_world_m=c.segment.end_m.copy(),
                              velocity_world_mps=np.zeros(3))
    for now in np.arange(c.segment.end_s, c.segment.end_s + .15, .01):
        c.control(SimpleNamespace(time_s=now, step_index=round(now * 1000)), resting, "ESTIMATED")
        if c.state == "FAILED":
            break
    assert c.state == "FAILED" and c.failure["hover_verified_at_s"] > c.segment.end_s


def test_corrupted_tail_proof_fails_closed_and_querying_future_does_not_advance_owner():
    plan, nav, _, _ = setup()
    plan.sample(16.)
    assert plan.phase == "main"
    nav.active_curve_proof["center_high_enu_m"][0] += .01
    with pytest.raises(NavigationRejected, match="CERTIFICATE_BINDING"):
        plan.at(15.)
    with pytest.raises(NavigationRejected, match="TIME_REVERSED"):
        plan.at(14.)


def test_invalid_tail_binding_cannot_authorize_a_fault_stop():
    plan, nav, _, _ = setup()
    c = ThroughRuntimeCoordinator(nav, {"stop_duration_s": 3.25},
                                  plan.leg.main.start_m.copy(), 0.)
    c.segment, c.state = None, "NAVIGATE"
    _, ref = plan.at(16.)
    nav.active_curve_proof["controls_enu_m"][0][0] += .01
    state = SimpleNamespace(position_world_m=ref.position_ref_world_m,
                            velocity_world_mps=ref.velocity_ref_world_mps)
    with pytest.raises(MissionTerminated, match="THROUGH_CERTIFICATE_BINDING"):
        c.begin_stop(SimpleNamespace(time_s=16., step_index=16000), state, "DEPTH_STALE")


def test_fault_cancels_armed_replacement_and_admission_cannot_be_bypassed():
    with pytest.raises(TypeError, match="independent"):
        VerifiedThroughLeg()
    plan, nav, events, _ = setup()
    original = plan.leg
    assert arm(plan, suffix(plan, 14.))
    c = ThroughRuntimeCoordinator(nav, {"stop_duration_s": 3.25},
                                  plan.leg.main.start_m.copy(), 0.)
    c.segment, c.state = None, "NAVIGATE"
    _, ref = plan.at(12.)
    state = SimpleNamespace(position_world_m=ref.position_ref_world_m,
                            velocity_world_mps=ref.velocity_ref_world_mps)
    c.begin_stop(SimpleNamespace(time_s=12., step_index=12000), state, "DEPTH_STALE")
    assert plan.pending is None
    assert any(e.get("reason") == "MISSION_FAULT" for e in events)
    plan.at(14.)
    assert plan.leg is original
