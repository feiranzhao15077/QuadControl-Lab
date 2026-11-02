"""Bezier reference and complete standard-braking-family proofs; no plant or truth map."""

from __future__ import annotations

import hashlib
import json
import time
from dataclasses import dataclass

import numpy as np

from controllers.reference import PositionReference
from navigation.observed_map import OCTANTS

MODEL = "OBSERVED_BEZIER_BRAKE_FAMILY_AABB_V1"
GUARD_M = 1e-9


def immutable(array):
    a = np.asarray(array, dtype=np.float64)
    return np.frombuffer(a.tobytes(), dtype=np.float64).reshape(a.shape)


def evaluate(points, u):
    work = np.asarray(points, dtype=float)
    for _ in range(len(work) - 1):
        work = (1 - u) * work[:-1] + u * work[1:]
    return work[0]


def elevate(points, degree=5):
    work = np.asarray(points, dtype=float)
    if work.ndim != 2 or len(work) - 1 > degree:
        raise ValueError("Invalid degree elevation")
    while len(work) <= degree:
        n = len(work)
        alpha = np.arange(1, n, dtype=float)[:, None] / n
        middle = alpha * work[:-1] + (1 - alpha) * work[1:]
        work = np.concatenate((work[:1], middle, work[-1:]))
    return work


def split_axis(points, axis):
    work = np.asarray(points)
    left = [np.take(work, 0, axis=axis)]
    right = [np.take(work, -1, axis=axis)]
    while work.shape[axis] > 1:
        n = work.shape[axis]
        work = (np.take(work, np.arange(n - 1), axis=axis)
                + np.take(work, np.arange(1, n), axis=axis)) / 2
        left.append(np.take(work, 0, axis=axis))
        right.append(np.take(work, -1, axis=axis))
    return np.stack(left, axis=axis), np.stack(right[::-1], axis=axis)


def norm_bound(net, depths):
    batches = np.asarray(net, dtype=float)[None]
    for axis, depth in enumerate(depths, 1):
        for _ in range(depth):
            left, right = split_axis(batches, axis)
            batches = np.concatenate((left, right))
    # Convexity of the Euclidean norm bounds the whole parameter domain.
    return float(np.nextafter(np.linalg.norm(batches, axis=-1).max(), np.inf) + 1e-12)


@dataclass(frozen=True)
class CurveSegment:
    start_s: float
    duration_s: float
    controls: np.ndarray
    phase: str = "NAVIGATE"

    def __post_init__(self):
        controls = immutable(self.controls)
        if (controls.shape != (6, 3) or not np.all(np.isfinite(controls))
                or not np.isfinite(self.start_s) or not np.isfinite(self.duration_s)
                or self.duration_s <= 0):
            raise ValueError("Invalid finite quintic curve")
        object.__setattr__(self, "controls", controls)

    @property
    def start_m(self):
        return self.controls[0]

    @property
    def end_m(self):
        return self.controls[-1]

    @property
    def end_s(self):
        return self.start_s + self.duration_s

    def derivative_controls(self, order):
        work = self.controls
        for degree in range(5, 5 - order, -1):
            work = degree * np.diff(work, axis=0) / self.duration_s
        return work

    def derivative(self, t, order):
        u = float(np.clip((t - self.start_s) / self.duration_s, 0, 1))
        return evaluate(self.derivative_controls(order), u)

    def evaluate(self, t):
        return PositionReference(
            position_ref_world_m=self.derivative(t, 0),
            velocity_ref_world_mps=self.derivative(t, 1),
            acceleration_ref_world_mps2=self.derivative(t, 2), yaw_ref_rad=0.0,
        )

    def jerk(self, t):
        return float(np.linalg.norm(self.derivative(t, 3)))

    def motion_bounds(self):
        return {name: norm_bound(self.derivative_controls(order), (5,))
                for order, name in enumerate(("speed_mps", "acceleration_mps2", "jerk_mps3"), 1)}


def make_curve(reference, t, target, duration):
    p = reference.position_ref_world_m
    v = reference.velocity_ref_world_mps
    a = reference.acceleration_ref_world_mps2
    end = np.asarray(target, dtype=float)
    return CurveSegment(t, duration, np.array([
        p, p + duration * v / 5, p + 2 * duration * v / 5 + duration**2 * a / 20,
        end, end, end,
    ]))


def brake_family(curve, stop_s):
    """Tensor Bezier net S(u,w) of every unchanged StopSegment starting along P(u)."""
    if not np.isfinite(stop_s) or stop_s <= 0:
        raise ValueError("Invalid stopping duration")
    p = curve.controls
    v = elevate(curve.derivative_controls(1))
    a = elevate(curve.derivative_controls(2))
    alpha = stop_s * np.array([0., 1 / 5, 2 / 5, 1 / 2, 1 / 2, 1 / 2])
    beta = stop_s**2 * np.array([0., 0., 1 / 20, 1 / 12, 1 / 12, 1 / 12])
    return immutable(p[:, None, :] + alpha[None, :, None] * v[:, None, :]
                     + beta[None, :, None] * a[:, None, :])


def family_bounds(net, stop_s):
    work = net
    result = {}
    for degree, name in zip((5, 4, 3), ("speed_mps", "acceleration_mps2", "jerk_mps3"),
                            strict=True):
        work = degree * np.diff(work, axis=1) / stop_s
        result[name] = norm_bound(work, (3, 3))
    return result


def certify_family(observed, curve, *, stop_s, limits, depth=7, max_cells=65536,
                   timeout_s=2.0):
    """Cover an enclosing rounded box using whole-volume leaves, never path samples.

    A parameter-wise convex-hull bound encloses P(u) and ALL standard stops S(u,w).
    The center box plus the original full spherical envelope must be sensor-covered.
    This routine reads the observed map; it does not add capsules, spheres or cells.
    """
    started = time.perf_counter()
    radius = float(observed.radius)
    if not np.isfinite(radius) or radius <= 0 or not 0 <= depth <= 10 or max_cells < 1:
        raise ValueError("Invalid certificate envelope or resource bound")
    if not np.isfinite(timeout_s) or timeout_s < 0:
        raise ValueError("Invalid certificate time budget")
    if set(limits) != {"speed_mps", "acceleration_mps2", "jerk_mps3"} or any(
        not np.isfinite(x) or x <= 0 for x in limits.values()
    ):
        raise ValueError("Invalid reference limits")
    net = brake_family(curve, stop_s)
    center_low = np.nextafter(net.min(axis=(0, 1)) - GUARD_M, -np.inf)
    center_high = np.nextafter(net.max(axis=(0, 1)) + GUARD_M, np.inf)
    motion, braking = curve.motion_bounds(), family_bounds(net, stop_s)
    result = {
        "model": MODEL, "accepted": False, "reason": "DYNAMIC_BOUND",
        "scope": "STATIC_OBSERVED_REFERENCE_AND_ALL_STANDARD_STOPS_NOT_FLIGHT_ACCEPTANCE",
        "start_s": curve.start_s, "duration_s": curve.duration_s, "stop_duration_s": stop_s,
        "controls_enu_m": curve.controls.tolist(), "center_low_enu_m": center_low.tolist(),
        "center_high_enu_m": center_high.tolist(), "original_envelope_radius_m": radius,
        "motion_bounds": motion, "brake_family_bounds": braking,
        "frame_sequences": [v.packet.sequence for v in observed.evidence_views],
        "map_revision": observed.revision, "checked_cells": 0, "covered_cells": 0,
        "spatial_depth": depth, "max_cells": max_cells, "numeric_expansion_m": GUARD_M,
        "witness": [],
    }
    digest = hashlib.sha256()

    def finish(reason, accepted=False):
        result.update(reason=reason, accepted=accepted, wall_s=time.perf_counter() - started,
                      leaf_bounds_sha256=digest.hexdigest())
        identity = {k: v for k, v in result.items() if k not in {"wall_s", "certificate_sha256"}}
        result["certificate_sha256"] = hashlib.sha256(json.dumps(
            identity, sort_keys=True, separators=(",", ":"), allow_nan=False,
        ).encode()).hexdigest()
        if accepted and time.perf_counter() - started >= timeout_s:
            return finish("TIME_BUDGET")
        result["wall_s"] = time.perf_counter() - started
        return result

    if any(motion[k] > limits[k] or braking[k] > limits[k] for k in limits):
        return finish("DYNAMIC_BOUND")
    low, high = (center_low - radius)[None], (center_high + radius)[None]
    codes = np.array([1], dtype=np.int64)
    if np.any(low[0] < observed.low) or np.any(high[0] > observed.high):
        return finish("WORLD_BOUNDS")
    for level in range(depth + 1):
        if time.perf_counter() - started >= timeout_s:
            return finish("TIME_BUDGET")
        # Exact AABB-to-AABB minimum distance: cells disjoint from H + ball(R) are irrelevant.
        gap = np.maximum(np.maximum(center_low - high, low - center_high), 0)
        relevant = np.linalg.norm(gap, axis=1) <= radius + GUARD_M
        result["witness"].extend({"code": int(code), "kind": "outside"}
                                 for code in codes[~relevant])
        low, high = low[relevant], high[relevant]
        codes = codes[relevant]
        if not len(low):
            return finish("FULL_VOLUME_COVERED", True)
        if result["checked_cells"] + len(low) > max_cells:
            return finish("CELL_BUDGET")
        result["checked_cells"] += len(low)
        covered = np.asarray(observed._covered(low, high), dtype=bool)
        if covered.shape != (len(low),):
            raise ValueError("Invalid observed coverage result")
        result["covered_cells"] += int(covered.sum())
        digest.update(low[covered].tobytes())
        digest.update(high[covered].tobytes())
        result["witness"].extend({"code": int(code), "kind": "covered"}
                                 for code in codes[covered])
        low, high = low[~covered], high[~covered]
        codes = codes[~covered]
        if time.perf_counter() - started >= timeout_s:
            return finish("TIME_BUDGET")
        if not len(low):
            return finish("FULL_VOLUME_COVERED", True)
        if level == depth:
            return finish("UNKNOWN_VOLUME")
        half = (high - low) / 2
        childlow = low[:, None] + OCTANTS[None] * half[:, None]
        low = childlow.reshape(-1, 3)
        high = (childlow + half[:, None]).reshape(-1, 3)
        codes = (codes[:, None] * 8 + np.arange(8)[None]).reshape(-1)
    return finish("UNKNOWN_VOLUME")
