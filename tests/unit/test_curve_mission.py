"""Curve-only fault guard binds a complete prior proof and preserves original stop policy."""

import copy
from types import SimpleNamespace

import numpy as np
import pytest

from navigation.curve_certificate import certify_family, make_curve
from navigation.curve_mission import CurveCoordinator
from navigation.mission import MissionTerminated, StopSegment


def coordinator():
    ref = SimpleNamespace(position_ref_world_m=np.array([0., 0, 2.5]),
                          velocity_ref_world_mps=np.array([.1, 0, 0]),
                          acceleration_ref_world_mps2=np.array([-.005, 0, 0]))
    curve = make_curve(ref, 0, [.4, .5, 2.5], 9.)
    space = SimpleNamespace(radius=1.2, low=np.array([-10., -10, 0]), high=np.array([10., 10, 6]),
                            revision=1, evidence_views=[],
                            _covered=lambda low, high: np.ones(len(low), dtype=bool))
    proof = certify_family(space, curve, stop_s=2,
                           limits={"speed_mps": .15, "acceleration_mps2": .15, "jerk_mps3": .3})
    assert proof["accepted"]
    c = object.__new__(CurveCoordinator)
    c.nav = SimpleNamespace(active_curve_proof=copy.deepcopy(proof), pending="old")
    c.reference = SimpleNamespace(at=lambda t: (curve, curve.evaluate(t)), time=450.)
    c.settings, c.source = {"stop_duration_s": 2}, "ESTIMATED"
    c.state, c.failure, c.transitions, c.entered = "NAVIGATE", None, [], 0
    c.last_accepted = None
    c.event = lambda e: None
    return c, curve


def test_valid_prior_curve_family_admits_unchanged_standard_stop():
    c, curve = coordinator()
    state = SimpleNamespace(position_world_m=curve.evaluate(3).position_ref_world_m,
                            velocity_world_mps=curve.evaluate(3).velocity_ref_world_mps)
    c.begin_stop(SimpleNamespace(time_s=3., step_index=3000), state, "DEPTH_TIMESTAMP_REJECTED")
    assert isinstance(c.segment, StopSegment) and c.segment.duration_s == 2
    assert c.failure["policy"] == "CERTIFIED_STOP_HOVER_THEN_TERMINATE"
    assert c.state == "HOVER" and c.nav.pending is None
    expected = StopSegment.from_reference(3., 2., curve.evaluate(3))
    assert np.array_equal(c.segment.points, expected.points)


@pytest.mark.parametrize("damage", ["missing", "box", "duration", "controls", "state"])
def test_missing_or_changed_family_certificate_never_admits_a_stop(damage):
    c, curve = coordinator()
    if damage == "missing":
        c.nav.active_curve_proof = None
    elif damage == "box":
        c.nav.active_curve_proof["center_high_enu_m"][0] += 1
    elif damage == "duration":
        c.settings["stop_duration_s"] = 1
    elif damage == "controls":
        c.nav.active_curve_proof["controls_enu_m"][0][0] += .1
    else:
        c.state = "READY"
    state = SimpleNamespace(position_world_m=curve.start_m, velocity_world_mps=np.zeros(3))
    with pytest.raises(MissionTerminated, match="OUTSIDE_CURVE"):
        c.begin_stop(SimpleNamespace(time_s=3., step_index=3000), state, "DEPTH_TIMESTAMP_REJECTED")
