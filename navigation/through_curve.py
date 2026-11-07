"""Component-only moving endpoint with a separately certified standard-stop tail.

No mission integration, map writes, clock ownership or acceptance of physical flight.
The tail needs its own all-time stop family: re-stopping while traversing the tail
need not remain inside the main curve's original one-stop family.
"""

import hashlib
import json
import time

import numpy as np

from navigation.curve_certificate import CurveSegment, brake_family, norm_bound
from navigation.curve_runway_limited import split_runway_proof
from navigation.mission import StopSegment

MODEL = "MOVING_ENDPOINT_AND_INDEPENDENT_STOP_TAIL_COMPONENT_V1"


def _vector(value):
    value = np.asarray(value, dtype=float)
    if value.shape != (3,) or not np.all(np.isfinite(value)):
        raise ValueError("Expected a finite three-vector")
    return value


def make_through_curve(reference, t, target, duration, terminal_velocity,
                       terminal_acceleration=(0., 0., 0.)):
    p, v, a = (_vector(x) for x in (
        reference.position_ref_world_m, reference.velocity_ref_world_mps,
        reference.acceleration_ref_world_mps2,
    ))
    end, vt, at = map(_vector, (target, terminal_velocity, terminal_acceleration))
    if not np.isfinite(duration) or duration <= 0:
        raise ValueError("Invalid moving-endpoint duration")
    return CurveSegment(t, duration, np.array([
        p, p + duration * v / 5, p + 2 * duration * v / 5 + duration**2 * a / 20,
        end - 2 * duration * vt / 5 + duration**2 * at / 20,
        end - duration * vt / 5, end,
    ]))


def standard_stop_tail(curve, stop_s):
    if not np.isfinite(stop_s) or stop_s <= 0:
        raise ValueError("Invalid stopping duration")
    stop = StopSegment.from_reference(curve.end_s, stop_s, curve.evaluate(curve.end_s))
    return CurveSegment(stop.start_s, stop.duration_s, stop.points)


def stable_identity(value):
    """Exclude timing only; retain every nested proof, witness and rejection."""
    if isinstance(value, dict):
        return {k: stable_identity(v) for k, v in value.items()
                if k not in {"wall_s", "certificate_sha256"}}
    if isinstance(value, list):
        return [stable_identity(v) for v in value]
    return value


def certificate_digest(result):
    return hashlib.sha256(json.dumps(stable_identity(result), sort_keys=True,
                                     separators=(",", ":"), allow_nan=False).encode()).hexdigest()


def certify_through_and_tail(space, curve, *, stop_s, limits, depth, split_depth,
                             deadline, tracking_budget, stop_distance):
    if (not np.isfinite(deadline) or not np.isfinite(tracking_budget) or tracking_budget < 0
            or not np.isfinite(stop_distance) or stop_distance <= 0
            or type(split_depth) is not int or not 0 <= split_depth <= 4):
        raise ValueError("Invalid moving-endpoint certificate budget")
    started = time.perf_counter()
    tail = standard_stop_tail(curve, stop_s)
    result = {
        "model": MODEL, "accepted": False,
        "scope": "COMPONENT_ONLY_NOT_RUNTIME_CUTOVER_OR_FLIGHT_ACCEPTANCE",
        "limits": dict(limits), "tracking_budget_m": tracking_budget,
        "stop_distance_m": stop_distance, "stop_duration_s": stop_s,
        "split_depth": split_depth, "spatial_depth": depth,
        "main_controls_enu_m": curve.controls.tolist(),
        "tail_controls_enu_m": tail.controls.tolist(),
        "main_start_s": curve.start_s, "main_duration_s": curve.duration_s,
        "tail_start_s": tail.start_s, "tail_duration_s": tail.duration_s,
        "proofs": {}, "reference_stop_displacement_bounds_m": {},
        "combined_control_polygon_m": float(sum(
            np.linalg.norm(np.diff(c.controls, axis=0), axis=1).sum() for c in (curve, tail)
        )),
    }

    def finish(reason, accepted=False):
        result.update(reason=reason, accepted=accepted, wall_s=time.perf_counter() - started)
        result["certificate_sha256"] = certificate_digest(result)
        if accepted and time.perf_counter() >= deadline:
            return finish("TIME_BUDGET")
        result["wall_s"] = time.perf_counter() - started
        return result

    for name, segment in (("main", curve), ("tail", tail)):
        if time.perf_counter() >= deadline:
            return finish("TIME_BUDGET")
        bound = norm_bound(brake_family(segment, stop_s) - segment.controls[:, None, :], (3, 3))
        result["reference_stop_displacement_bounds_m"][name] = bound
        if bound + 2 * tracking_budget > stop_distance:
            return finish(name.upper() + "_STOP_DISTANCE_BUDGET")
        if time.perf_counter() >= deadline:
            return finish("TIME_BUDGET")
        proof = split_runway_proof(space, segment, stop_s, limits, depth, split_depth, deadline)
        result["proofs"][name] = proof
        if not proof["accepted"]:
            return finish(name.upper() + "_" + proof["reason"])
    if time.perf_counter() >= deadline:
        return finish("TIME_BUDGET")
    return finish("MAIN_AND_TAIL_FULL_VOLUME_COVERED", True)
