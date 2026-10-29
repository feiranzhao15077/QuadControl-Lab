"""Bounded calibration references and offline information prediction.

References and flatness sensor means are never physical vehicle states. Closed
loop trials, when requested by the frozen harness, use the existing formal plant.
"""

import math

import numpy as np

from core.state import (
    euler_zyx_from_quaternion,
    quaternion_conjugate,
    quaternion_from_rotation,
    quaternion_multiply,
    rotation_from_quaternion,
)
from estimation.navigation.filter import rotation_increment
from navigation.heading_observability import SensorSample
from navigation.heading_observability_fullrate import preintegrate_blocks, whiten_system
from navigation.reference import ReferencePlan
from navigation.world import segment_box_distance


def segment_duration(distance, limits, dt):
    if distance <= 0 or not math.isfinite(distance):
        raise ValueError("Excursion must be finite and positive")
    raw = max(
        1.0,
        1.875 * distance / limits["speed_mps"],
        math.sqrt((10 / math.sqrt(3)) * distance / limits["acceleration_mps2"]),
        (60 * distance / limits["jerk_mps3"]) ** (1 / 3),
    )
    return math.ceil(raw / dt) * dt


def analytic_limits(distance, duration):
    return {
        "speed_mps": 1.875 * distance / duration,
        "acceleration_mps2": (10 / math.sqrt(3)) * distance / duration**2,
        "jerk_mps3": 60 * distance / duration**3,
    }


class CalibrationPlan(ReferencePlan):
    def __init__(self, center, distance, cycles, duration, hold_s=2.0):
        self.segments, self.arrivals = [], []
        self.position, self.time, self.protocol = np.array(center, dtype=float), 0.0, {}
        self.add(self.position, hold_s, "HOVER")
        self.motion_start_s = self.time
        for _ in range(cycles):
            for offset in (
                [distance, 0.0, 0.0],
                [0.0, 0.0, 0.0],
                [0.0, distance, 0.0],
                [0.0, 0.0, 0.0],
            ):
                self.add(np.asarray(center) + offset, duration, "NAVIGATE")
        self.motion_end_s = self.time
        self.add(self.position, hold_s, "HOVER")
        self.arrivals = [(self.time, self.position.copy())]


def geometry_bound(plan, world):
    """Exact line bounds apply to monotone quintic segments; audit map only."""
    minimum = math.inf
    feasible = True
    for segment in plan.segments:
        a, b = segment.start_m, segment.end_m
        feasible &= world.line_free(a, b)
        obstacle = min((segment_box_distance(a, b, box) for box in world.boxes), default=math.inf)
        boundary = min(
            min(
                a[k] - world.low[k], b[k] - world.low[k], world.high[k] - a[k], world.high[k] - b[k]
            )
            for k in range(3)
        )
        minimum = min(minimum, obstacle - world.radius, boundary - world.radius)
    return {
        "known_map_envelope_free": bool(feasible),
        "nominal_surface_clearance_lower_bound_m": minimum,
        "required_inflation_m": world.inflation,
        "map_role": "OFFLINE_KNOWN_MAP_DESIGN_AUDIT_NOT_OBSERVED_FOREST_CERTIFICATE",
    }


def flatness_rotation(acceleration, gravity):
    thrust = np.asarray(acceleration) + np.array([0.0, 0.0, gravity])
    z = thrust / np.linalg.norm(thrust)
    y = np.cross(z, [1.0, 0.0, 0.0])
    y /= np.linalg.norm(y)
    x = np.cross(y, z)
    return np.column_stack((x, y, z))


def nominal_sensors(plan, cfg, dt):
    """Flatness-compatible tilted mean IMU, not a second vehicle simulation.

    Interval force matches delta velocity under midpoint rotation. Position
    discretization remains the existing midpoint model's approximation.
    """
    records, previous_q, previous_v = [], None, None
    segment_index = 0
    for index in range(round(plan.time / dt) + 1):
        t = index * dt
        while (
            segment_index < len(plan.segments) - 1
            and t >= plan.segments[segment_index].end_s - 1e-10
        ):
            segment_index += 1
        reference = plan.segments[segment_index].evaluate(t)
        q = quaternion_from_rotation(
            flatness_rotation(reference.acceleration_ref_world_mps2, cfg["gravity_mps2"])
        )
        if index:
            delta_q = quaternion_multiply(quaternion_conjugate(previous_q), q)
            if delta_q[0] < 0:
                delta_q = -delta_q
            magnitude = np.linalg.norm(delta_q[1:])
            angle = 2 * math.atan2(magnitude, delta_q[0])
            delta_angle = (
                delta_q[1:] * (angle / magnitude) if magnitude > 1e-14 else 2 * delta_q[1:]
            )
            midpoint = quaternion_multiply(previous_q, rotation_increment(delta_angle / 2))
            acceleration = (reference.velocity_ref_world_mps - previous_v) / dt
            force = rotation_from_quaternion(midpoint).T @ (
                acceleration + np.array([0.0, 0.0, cfg["gravity_mps2"]])
            )
        else:
            force, delta_angle = np.array([0.0, 0.0, cfg["gravity_mps2"]]), None
        aid = abs(t / cfg["sample_period_s"] - round(t / cfg["sample_period_s"])) < 1e-8
        records.append(
            SensorSample(
                t,
                tuple(force),
                tuple(force * dt) if index else None,
                tuple(delta_angle) if index else None,
                dt if index else 0.0,
                tuple(reference.position_ref_world_m) if aid else None,
                euler_zyx_from_quaternion(q)[2] if aid else None,
            )
        )
        previous_q, previous_v = q, reference.velocity_ref_world_mps
    return tuple(records)


def predict_windows(samples, cfg, durations):
    """Fisher design prediction at noiseless mean; no injected bias or truth fit."""
    blocks = preintegrate_blocks(samples, max(durations), cfg)
    result = []
    for duration in durations:
        window = [row for row in blocks if row[0].time_s <= duration + 1e-9]
        a, _ = whiten_system(window, np.array([1.0, 0.0, 0.0, 0.0]), cfg)
        nuisance = a[:, :9]
        projection = (
            a[:, 9] - nuisance @ np.linalg.lstsq(nuisance, a[:, 9], rcond=cfg["svd_rcond"])[0]
        )
        information = float(projection @ projection)
        reference = float(a[:, 9] @ a[:, 9])
        observable = information > cfg["relative_information_floor"] * reference
        halfwidth = 1.96 / math.sqrt(information) if observable else None
        result.append(
            {
                "end_s": window[-1][0].time_s,
                "selected_samples": len(window),
                "information_rad_minus2": information,
                "predicted_local_95_halfwidth_rad": halfwidth,
                "precision_pass": observable and halfwidth <= cfg["maximum_local_95_halfwidth_rad"],
            }
        )
    return result
