"""Sensor-only attitude seed from position curvature and IMU displacement.

This supplies an optimization starting point, never a prior or control estimate.
Initial position and velocity are projected out before proper-rotation alignment.
"""

import math

import numpy as np

from core.state import quaternion_from_rotation, rotation_from_quaternion

MODEL = "POSITION_IMU_CURVATURE_SEED_V1"


def position_seed(blocks, config):
    if len(blocks) < 4:
        raise ValueError("Position seed requires at least four aiding epochs")
    times = np.asarray([b[0].time_s for b in blocks], dtype=float)
    if times[0] != 0 or not np.all(np.diff(times) > 0):
        raise ValueError("Position seed requires an increasing rebased timeline")
    displacement = np.asarray([b[1] for b in blocks], dtype=float)
    positions = np.asarray([b[0].position for b in blocks], dtype=float)
    if displacement.shape != (len(times), 3) or positions.shape != displacement.shape:
        raise ValueError("Position seed requires actual three-dimensional position aids")
    if not np.isfinite(displacement).all() or not np.isfinite(positions).all():
        raise ValueError("Position seed requires finite raw position and IMU values")
    target = positions.copy()
    target[:, 2] += 0.5 * config["gravity_mps2"] * times**2
    nuisance = np.column_stack((np.ones(len(times)), times / times[-1]))
    # Only remove affine translation. No known velocity or stationary constraint.
    body = displacement - nuisance @ np.linalg.lstsq(nuisance, displacement, rcond=None)[0]
    world = target - nuisance @ np.linalg.lstsq(nuisance, target, rcond=None)[0]
    body_axes = np.linalg.svd(body, compute_uv=False)
    world_axes = np.linalg.svd(world, compute_uv=False)
    # A numerical rank guard plus a conservative position-noise excitation guard.
    # This is not a confidence bound; temporal IMU errors remain correlated.
    axis_floor = 3.5 * config["position_std_m"] * math.sqrt(len(times))
    report = {
        "model": MODEL,
        "aiding_samples": len(times),
        "body_singular_values_m": body_axes.tolist(),
        "world_singular_values_m": world_axes.tolist(),
        "minimum_second_world_axis_m": axis_floor,
        "scope": "INITIAL_GUESS_ONLY_NO_ADDITIONAL_INFORMATION_OR_PRIOR",
    }
    if body_axes[0] <= 0 or body_axes[1] <= 1e-6 * body_axes[0] or world_axes[1] <= axis_floor:
        return None, {**report, "status": "INSUFFICIENT_CURVATURE_EXCITATION"}
    u, _, vt = np.linalg.svd(world.T @ body)
    orientation = u @ np.diag([1.0, 1.0, np.linalg.det(u @ vt)]) @ vt
    q = quaternion_from_rotation(orientation)
    mismatch = world - body @ rotation_from_quaternion(q).T
    report.update(
        status="SEEDED",
        projected_position_rms_m=float(np.sqrt(np.mean(mismatch**2))),
        initial_quaternion_wxyz=q.tolist(),
    )
    return q, report


def identify_seeded(blocks, calibration, decision, references):
    from navigation.heading_gyro_constraint import identify_gyro

    initial_q, initialization = position_seed(blocks, calibration)
    if initial_q is None:
        return {
            "status": "UNAVAILABLE_SENSOR_INITIALIZATION",
            "initialization": initialization,
            "end_change_rad": None,
            "local_std_rad": None,
            "action": "UNRESOLVED_NO_CERTIFICATE_RENEWAL",
        }
    fit = identify_gyro(blocks, calibration, decision, references, initial_q=initial_q)
    fit["initialization"] = initialization
    fit["local_envelope_origin"] = "POSITION_IMU_SEED_NOT_FIRST_PACKET_ACCELEROMETER"
    return fit
