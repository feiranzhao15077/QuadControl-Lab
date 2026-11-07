"""Moving boundary PVA, independently covered fallback, and fail-closed regressions."""

import copy
import time
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from controllers.reference import PositionReference
from navigation.curve_certificate import CurveSegment, brake_family
from navigation.through_curve import (
    certify_through_and_tail,
    make_through_curve,
    standard_stop_tail,
)
from tools.accept_rolling import read
from tools.audit_through_curve import verify

SPEC = read(Path(__file__).resolve().parents[2]
            / "configs/autonomy/through_curve_component_v1.json")


def space(free_x=None):
    return SimpleNamespace(
        radius=SPEC["fixture_envelope_radius_m"],
        low=np.array(SPEC["fixture_world_min_enu_m"]),
        high=np.array(SPEC["fixture_world_max_enu_m"]), revision=7, evidence_views=[],
        spheres=[], certified_capsules=[],
        _covered=lambda low, high: (np.ones(len(low), dtype=bool) if free_x is None
                                    else high[:, 0] <= free_x),
    )


def certify(observed, curve, deadline=None):
    s = SPEC["settings"]
    return certify_through_and_tail(
        observed, curve, stop_s=s["stop_duration_s"], limits=s["limits"],
        depth=s["spatial_depth"], split_depth=s["split_depth"],
        deadline=(time.perf_counter() + SPEC["component_timeout_s"]
                  if deadline is None else deadline),
        tracking_budget=s["tracking_budget_m"], stop_distance=s["stop_distance_m"],
    )


def turning_curve():
    reference = PositionReference(np.array([0., 0., 2.5]), 0.,
                                  np.array([0.4, 0., 0.]), np.zeros(3))
    return make_through_curve(reference, 10., [1.5, 1., 2.5], 5., [0.25, 0.25, 0.])


def test_boundary_pva_tail_c2_rest_and_immutable_inputs():
    rng = np.random.default_rng(20261107)
    for _ in range(30):
        start = rng.normal(size=(3, 3))
        target = rng.normal(size=(3, 3))
        before = start.copy(), target.copy()
        ref = PositionReference(start[0], 0., start[1], start[2])
        curve = make_through_curve(ref, 2., target[0], 4., target[1], target[2])
        for t, expected in ((curve.start_s, start), (curve.end_s, target)):
            np.testing.assert_allclose([curve.derivative(t, i) for i in range(3)],
                                       expected, atol=2e-14, rtol=0.)
        tail = standard_stop_tail(curve, 3.25)
        np.testing.assert_allclose([tail.derivative(tail.start_s, i) for i in range(3)],
                                   target, atol=2e-14, rtol=0.)
        np.testing.assert_allclose([tail.derivative(tail.end_s, i) for i in (1, 2)], 0., atol=1e-14)
        np.testing.assert_array_equal(start, before[0])
        np.testing.assert_array_equal(target, before[1])
        assert not curve.controls.flags.writeable and not tail.controls.flags.writeable
    with pytest.raises(ValueError, match="three-vector"):
        make_through_curve(ref, 0., [np.nan, 0., 0.], 4., [1., 0., 0.])
    with pytest.raises(ValueError):
        standard_stop_tail(curve, 0.)


def test_turn_full_main_and_tail_proofs_independent_audit_and_no_map_writes():
    observed = space()
    proof = certify(observed, turning_curve())
    assert proof["accepted"], proof["reason"]
    assert verify(observed, proof, SPEC["settings"])["status"] == "PASS"
    assert observed.revision == 7 and not observed.spheres and not observed.certified_capsules
    damaged = copy.deepcopy(proof)
    damaged["tail_controls_enu_m"][0][0] += 0.001
    with pytest.raises(AssertionError):
        verify(observed, damaged, SPEC["settings"])


def test_main_coverage_is_insufficient_for_restopping_inside_the_tail():
    curve = CurveSegment(0., 5., np.column_stack((np.linspace(0., 1., 6),
                                                np.zeros(6), np.full(6, 2.5))))
    observed = space(float(brake_family(curve, 3.25)[:, :, 0].max()) + 1.2 + 1e-5)
    proof = certify(observed, curve)
    assert proof["proofs"]["main"]["accepted"]
    assert not proof["accepted"] and proof["reason"] == "TAIL_UNKNOWN_VOLUME"
    assert not proof["proofs"]["tail"]["accepted"]


def test_expired_budget_never_accepts_or_starts_spatial_proofs():
    proof = certify(space(), turning_curve(), time.perf_counter() - 1.)
    assert not proof["accepted"] and proof["reason"] == "TIME_BUDGET"
    assert proof["proofs"] == {}


def test_dynamic_and_stop_distance_budgets_still_reject():
    fast = CurveSegment(0., 5., np.column_stack((np.linspace(0., 8., 6),
                                               np.zeros(6), np.full(6, 2.5))))
    assert certify(space(), fast)["reason"] == "MAIN_STOP_DISTANCE_BUDGET"
    # A 1.05m/s line fits the original stop displacement budget but still fails
    # the unchanged 1m/s reference bound in completely known free space.
    curve = CurveSegment(0., 5., np.column_stack((np.linspace(0., 5.25, 6),
                                                np.zeros(6), np.full(6, 2.5))))
    result = certify(space(), curve)
    assert not result["accepted"] and result["reason"] == "MAIN_DYNAMIC_BOUND"
