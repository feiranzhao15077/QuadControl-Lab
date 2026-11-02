"""Whole-domain polynomial/family bounds and conservative occupied/unknown-volume refusal."""

import copy
import hashlib
import json
from types import SimpleNamespace

import numpy as np
import pytest

from navigation.curve_certificate import (
    CurveSegment,
    brake_family,
    certify_family,
    elevate,
    evaluate,
    family_bounds,
    make_curve,
)
from navigation.mission import StopSegment
from tools.audit_curve_certificate import verify

LIMITS = {"speed_mps": .15, "acceleration_mps2": .15, "jerk_mps3": .3}


def curve():
    ref = SimpleNamespace(position_ref_world_m=np.array([0., 0, 2.5]),
                          velocity_ref_world_mps=np.array([.10, 0, 0]),
                          acceleration_ref_world_mps2=np.array([-.005, 0, 0]))
    return make_curve(ref, 10., [.4, .5, 2.5], 9.)


def observed(*, hole=False, known=True):
    def covered(low, high):
        good = np.ones(len(low), dtype=bool) if known else np.zeros(len(low), dtype=bool)
        if hole:
            good &= (high[:, 0] < .23) | (low[:, 0] > .24)
        return good

    return SimpleNamespace(radius=1.2, low=np.array([-10., -10, 0]),
                           high=np.array([10., 10, 6]), revision=7, evidence_views=[],
                           _covered=covered, spheres=[], certified_capsules=[])


@pytest.mark.parametrize("count", [2, 3, 4, 5])
def test_degree_elevation_preserves_polynomial(count):
    p = np.arange(count * 3).reshape(count, 3) ** 2 / 17
    elevated = elevate(p)
    for u in np.linspace(0, 1, 31):
        assert np.max(np.abs(evaluate(p, u) - evaluate(elevated, u))) < 1e-12


def test_reference_is_c2_at_start_and_rest_at_end_and_immutable():
    c = curve()
    start, end = c.evaluate(c.start_s), c.evaluate(c.end_s)
    assert np.max(np.abs(start.position_ref_world_m - [0, 0, 2.5])) < 1e-12
    assert np.max(np.abs(start.velocity_ref_world_mps - [.1, 0, 0])) < 1e-12
    assert np.max(np.abs(start.acceleration_ref_world_mps2 - [-.005, 0, 0])) < 1e-12
    assert np.max(np.abs(end.position_ref_world_m - [.4, .5, 2.5])) < 1e-12
    assert np.linalg.norm(end.velocity_ref_world_mps) < 1e-12
    assert np.linalg.norm(end.acceleration_ref_world_mps2) < 1e-12
    with pytest.raises(ValueError):
        c.controls[0, 0] = 99


def test_tensor_equals_existing_stop_at_every_tested_curve_and_brake_parameter():
    c = curve()
    net = brake_family(c, 2.)
    bounds = family_bounds(net, 2.)
    for u in np.linspace(0, 1, 19):
        t = c.start_s + u * c.duration_s
        stop = StopSegment.from_reference(t, 2., c.evaluate(t))
        family_controls = evaluate(net, u)
        assert np.max(np.abs(family_controls - stop.points)) < 1e-12
        for w in np.linspace(0, 1, 17):
            assert np.max(np.abs(evaluate(family_controls, w)
                                 - stop.evaluate(t + w * 2).position_ref_world_m)) < 1e-12
            assert np.linalg.norm(stop.evaluate(t + w * 2).velocity_ref_world_mps) \
                <= bounds["speed_mps"]
            assert np.linalg.norm(stop.evaluate(t + w * 2).acceleration_ref_world_mps2) \
                <= bounds["acceleration_mps2"]
            assert stop.jerk(t + w * 2) <= bounds["jerk_mps3"]


def test_full_reference_and_brake_family_volume_can_be_covered_without_mutating_map():
    o = observed()
    p = certify_family(o, curve(), stop_s=2, limits=LIMITS)
    assert p["accepted"] and p["reason"] == "FULL_VOLUME_COVERED"
    assert p["covered_cells"] == p["checked_cells"] == 1
    assert o.spheres == o.certified_capsules == []
    assert len(p["certificate_sha256"]) == 64
    low, high = np.array(p["center_low_enu_m"]), np.array(p["center_high_enu_m"])
    for u in np.linspace(0, 1, 31):
        stop = StopSegment.from_reference(0, 2, curve().evaluate(10 + 9 * u))
        assert np.all(stop.points >= low) and np.all(stop.points <= high)


@pytest.mark.parametrize("kind", ["unknown", "interior_hole", "cell_budget", "time_budget"])
def test_unknown_interior_and_budget_exhaustion_never_admit(kind):
    o = observed(hole=kind == "interior_hole", known=kind != "unknown")
    kwargs = {"depth": 3}
    if kind == "cell_budget":
        o = observed(known=False)
        kwargs["max_cells"] = 1
    if kind == "time_budget":
        kwargs["timeout_s"] = 0
    p = certify_family(o, curve(), stop_s=2, limits=LIMITS, **kwargs)
    assert not p["accepted"]
    assert p["reason"] in {"UNKNOWN_VOLUME", "CELL_BUDGET", "TIME_BUDGET"}


def test_world_and_dynamic_bounds_are_checked_before_volume_admission():
    c = curve()
    too_fast = CurveSegment(0, .5, c.controls)
    p = certify_family(observed(), too_fast, stop_s=2, limits=LIMITS)
    assert not p["accepted"] and p["reason"] == "DYNAMIC_BOUND"
    o = observed()
    o.low[0] = 0
    p = certify_family(o, c, stop_s=2, limits=LIMITS)
    assert not p["accepted"] and p["reason"] == "WORLD_BOUNDS"


def test_free_reference_envelope_does_not_waive_additional_brake_family_volume():
    c = curve()
    o = observed()
    limit = c.controls[:, 0].max() + o.radius + 1e-6
    o._covered = lambda low, high: high[:, 0] <= limit
    assert brake_family(c, 2)[:, :, 0].max() + o.radius > limit
    p = certify_family(o, c, stop_s=2, limits=LIMITS, depth=5)
    assert not p["accepted"] and p["reason"] == "UNKNOWN_VOLUME"


@pytest.mark.parametrize("subdivide", [False, True])
def test_independent_power_basis_and_exact_partition_audit(subdivide):
    o = observed()
    if subdivide:
        o._covered = lambda low, high: (high - low).max(axis=1) < 1
    p = certify_family(o, curve(), stop_s=2, limits=LIMITS)
    assert p["accepted"]
    assert verify(o, p, LIMITS)["exact_prefix_free_partition"]


@pytest.mark.parametrize("damage", ["missing", "overlap", "brake_box"])
def test_rehashed_incomplete_or_invalid_certificate_is_rejected(damage):
    o = observed()
    o._covered = lambda low, high: (high - low).max(axis=1) < 1
    p = copy.deepcopy(certify_family(o, curve(), stop_s=2, limits=LIMITS))
    assert p["accepted"] and len(p["witness"]) > 1
    if damage == "missing":
        p["witness"].pop()
    elif damage == "overlap":
        p["witness"].append({"code": 1, "kind": "covered"})
    else:
        p["center_high_enu_m"][0] = float(curve().controls[:, 0].max())
    identity = {k: v for k, v in p.items() if k not in {"wall_s", "certificate_sha256"}}
    p["certificate_sha256"] = hashlib.sha256(json.dumps(
        identity, sort_keys=True, separators=(",", ":"), allow_nan=False,
    ).encode()).hexdigest()
    with pytest.raises(AssertionError):
        verify(o, p, LIMITS)


@pytest.mark.parametrize("duration", [0, -1, float("nan"), float("inf")])
def test_invalid_curves_are_rejected(duration):
    with pytest.raises(ValueError):
        CurveSegment(0, duration, curve().controls)
