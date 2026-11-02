"""Whole-curve feasibility, reference continuity and non-mutating rolling rejection."""

from types import SimpleNamespace

import numpy as np
import pytest

from navigation.reference import Segment
from navigation.rolling import RollingNavigator, hull_bounds, splice

LIMITS = {"speed_mps": .15, "acceleration_mps2": .15, "jerk_mps3": .3}


@pytest.mark.parametrize("axis", [np.array([1., 0, 0]), np.array([-1., 0, 0]),
                                 np.array([.6, .8, 0])])
def test_splice_matches_pva_and_stops_without_exceeding_whole_curve_limits(axis):
    old = Segment(0, 12.5, np.array([0., 0, 2.5]), np.array([0., 0, 2.5]) + axis,
                  "NAVIGATE")
    t = .55 * old.duration_s
    before = old.evaluate(t)
    new = splice(before, t, old.end_m + axis, LIMITS)
    assert new is not None
    after, end = new.evaluate(t), new.evaluate(new.end_s)
    for name in ("position_ref_world_m", "velocity_ref_world_mps", "acceleration_ref_world_mps2"):
        assert np.max(np.abs(getattr(before, name) - getattr(after, name))) < 1e-12
    assert np.linalg.norm(after.velocity_ref_world_mps) > .1
    assert np.max(np.abs(end.position_ref_world_m - new.end_m)) < 1e-12
    assert np.linalg.norm(end.velocity_ref_world_mps) < 1e-12
    assert np.linalg.norm(end.acceleration_ref_world_mps2) < 1e-12
    bounds = new.bounds()
    assert bounds["position_m"][0] >= 0
    assert bounds["position_m"][1] <= np.linalg.norm(new.end_m - new.start_m)
    assert bounds["speed_mps"][0] >= -1e-12
    for time_s in np.linspace(t, new.end_s, 500):
        ref = new.evaluate(time_s)
        assert np.linalg.norm(ref.velocity_ref_world_mps) <= LIMITS["speed_mps"]
        assert np.linalg.norm(ref.acceleration_ref_world_mps2) <= LIMITS["acceleration_mps2"]
        assert new.jerk(time_s) <= LIMITS["jerk_mps3"]


def test_subdivision_bounds_are_conservative_and_tighter_than_original_hull():
    points = np.array([0., 4., 0., -1., 0.])
    low, high = hull_bounds(points)
    assert points.min() < low < 0 < high < points.max()
    for u in np.linspace(0, 1, 501):
        work = points.copy()
        while len(work) > 1:
            work = (1 - u) * work[:-1] + u * work[1:]
        assert low <= work[0] <= high


@pytest.mark.parametrize("kind", ["corner", "reversal", "uncertified", "timeout", "path_budget"])
def test_failed_extension_does_not_mutate_prior_reference_or_cumulative_budgets(monkeypatch, kind):
    from navigation import rolling

    old = Segment(0, 12.5, np.array([0., 0, 2.5]), np.array([1., 0, 2.5]), "NAVIGATE")
    t = .55 * old.duration_s
    ref = old.evaluate(t)
    target = [2., 0, 2.5]
    if kind == "corner":
        target = [1., 1., 2.5]
    elif kind == "reversal":
        target = [0., 0, 2.5]
    monkeypatch.setattr(rolling, "plan_path", lambda *args: {
        "lattice_path_enu_m": [tuple(old.end_m), tuple(target)]
    })
    nav = object.__new__(RollingNavigator)
    nav.settings = {"settled_error_m": .03, "horizon_m": 1,
                    "certificate_subdivision_depth": 4, "maximum_executed_path_m": 20}
    nav.protocol = {"planner": {"timeout_s": 0 if kind == "timeout" else 2}}
    nav.plan = SimpleNamespace(current=old, goal=np.array([4., 0, 2.5]), limits=LIMITS)
    nav.visits, nav.certificate_nodes = {}, 0
    nav.map = SimpleNamespace(certify=lambda *args: (kind != "uncertified", 1))
    nav.executed_reference_length = 20 if kind == "path_budget" else 1
    budget = nav.executed_reference_length
    result = nav._try_roll(SimpleNamespace(time_s=t),
                           SimpleNamespace(position_world_m=ref.position_ref_world_m),
                           old, ref, rolling.time.perf_counter())
    assert result != "ACCEPTED"
    assert nav.plan.current is old and nav.executed_reference_length == budget


def test_stale_or_wrong_source_rejected_before_any_roll(monkeypatch):
    from navigation.online import NavigationRejected

    nav = object.__new__(RollingNavigator)
    old = Segment(0, 10, np.zeros(3), np.array([1., 0, 0]), "NAVIGATE")
    nav.plan = SimpleNamespace(at=lambda t: (old, old.evaluate(t)))
    nav.source = "ESTIMATED"
    with pytest.raises(NavigationRejected, match="SOURCE"):
        nav.control(SimpleNamespace(time_s=6), object(), "IDEAL_BENCHMARK")


def test_turning_or_reversed_velocity_cannot_be_spliced():
    ref = SimpleNamespace(position_ref_world_m=np.zeros(3),
                          velocity_ref_world_mps=np.array([0., .1, 0]),
                          acceleration_ref_world_mps2=np.zeros(3))
    assert splice(ref, 0, np.array([1., 0, 0]), LIMITS) is None
    ref.velocity_ref_world_mps = np.array([-.1, 0, 0])
    assert splice(ref, 0, np.array([1., 0, 0]), LIMITS) is None
