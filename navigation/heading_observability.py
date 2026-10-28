"""Offline local heading-offset identifiability; never connected to control.

Unknown initial position, velocity and attitude are nuisance parameters, without
priors. IMU biases are assumed known zero, as in the existing sensor protocol.
"""

import json
import math
from dataclasses import dataclass

import numpy as np

from core.state import (
    quaternion_from_euler_zyx,
    quaternion_multiply,
    rotation_from_quaternion,
    skew_symmetric,
)
from estimation.navigation.filter import heading_jacobian, propagate, rotation_increment, wrap
from estimation.navigation.noise_covariance import interval_covariance


@dataclass(frozen=True)
class SensorSample:
    time_s: float
    force: tuple
    delta_velocity: tuple | None
    delta_angle: tuple | None
    interval_s: float
    position: tuple | None
    heading: float | None


def load_sensors(estimation_path, position_path):
    """Project mixed historical logs to a strict, sensor-only value contract.

    No estimator output, truth, innovations, perturbation metadata or scenario
    configuration is returned or used. Backup local positions remain continuous.
    """
    positions = {}
    with open(position_path, encoding="utf-8") as stream:
        for line in stream:
            row = json.loads(line)
            if row["source"] != "SIMULATED_BACKUP_POSITION_FIX":
                raise ValueError("Unexpected position source")
            if not row["dropped"]:
                positions[round(row["time_s"], 9)] = tuple(row["position_enu_m"])
    samples = []
    with open(estimation_path, encoding="utf-8") as stream:
        for line in stream:
            row = json.loads(line)
            samples.append(
                SensorSample(
                    float(row["time_s"]),
                    tuple(row["imu_specific_force"]),
                    None
                    if row["delta_velocity_body_mps"] is None
                    else tuple(row["delta_velocity_body_mps"]),
                    None
                    if row["delta_angle_body_rad"] is None
                    else tuple(row["delta_angle_body_rad"]),
                    float(row["integrated_interval_s"]),
                    positions.get(round(row["time_s"], 9)),
                    row["heading_fix"],
                )
            )
    return tuple(samples)


def _preintegrate(samples, duration_s, cfg):
    p, v, q = np.zeros(3), np.zeros(3), np.array([1.0, 0.0, 0.0, 0.0])
    covariance = np.zeros((9, 9))
    cross = np.zeros((9, 0))
    selected, covariances = [], []
    previous = samples[0].time_s
    if previous != 0:
        raise ValueError("Record must begin at zero")
    for index, sample in enumerate(samples):
        t = sample.time_s
        if t > duration_s + 1e-9:
            break
        values = [t, sample.interval_s, *sample.force]
        if index:
            dt = t - previous
            if not 0 < dt <= 0.010000001 or abs(dt - sample.interval_s) > 1e-9:
                raise ValueError("Missing or inconsistent IMU interval")
            if sample.delta_angle is None or sample.delta_velocity is None:
                raise ValueError("Missing interval IMU")
            values.extend((*sample.delta_angle, *sample.delta_velocity))
            force = np.asarray(sample.delta_velocity) / dt
            omega = np.asarray(sample.delta_angle) / dt
            noise = interval_covariance(
                q, force, omega, dt, cfg["accel_density"], cfg["gyro_density"]
            )
            p, v, q, transition = propagate(p, v, q, force, omega, dt, 0.0)
            covariance = transition @ covariance @ transition.T + noise
            cross = transition @ cross
        if not np.all(np.isfinite(values)):
            raise ValueError("Nonfinite IMU")
        previous = t
        if abs(t / cfg["sample_period_s"] - round(t / cfg["sample_period_s"])) > 1e-8:
            continue
        if sample.position is None or sample.heading is None:
            raise ValueError("Selected aid missing; no interpolation or source switch")
        if len(sample.position) != 3 or not np.all(np.isfinite([*sample.position, sample.heading])):
            raise ValueError("Invalid aiding measurement")
        covariances.append((cross.copy(), covariance.copy()))
        selected.append((sample, p.copy(), q.copy()))
        cross = np.column_stack((cross, covariance))
    if len(selected) < 4:
        raise ValueError("Too few aiding measurements")
    return selected, covariances


def _linear_system(selected, covariances, q0, cfg):
    n = len(selected)
    design, residual = np.zeros((4 * n, 10)), np.zeros(4 * n)
    joint = np.zeros((4 * n, 4 * n))
    observation = []
    rotation0 = rotation_from_quaternion(q0)
    for i, (sample, displacement, relative_q) in enumerate(selected):
        t = sample.time_s
        q = quaternion_multiply(q0, relative_q)
        yaw, h = heading_jacobian(q)
        rotation = rotation_from_quaternion(q)
        d = rotation0 @ displacement
        rows = slice(4 * i, 4 * i + 4)
        design[4 * i : 4 * i + 3, :3] = np.eye(3)
        design[4 * i : 4 * i + 3, 3:6] = t * np.eye(3)
        design[4 * i : 4 * i + 3, 6:9] = -skew_symmetric(d)
        design[4 * i + 3, 6:9] = h[0, 6:9] @ rotation.T
        design[4 * i + 3, 9] = 1.0
        residual[4 * i : 4 * i + 3] = (
            np.asarray(sample.position)
            - d
            + np.array([0.0, 0.0, 0.5 * cfg["gravity_mps2"] * t * t])
        )
        residual[4 * i + 3] = wrap(sample.heading - yaw)
        g = np.zeros((4, 9))
        g[:3, :3] = rotation0
        g[3, 6:9] = h[0, 6:9]
        observation.append(g)
        cross, covariance = covariances[i]
        joint[rows, rows] = g @ covariance @ g.T
        joint[rows, rows] += np.diag(
            [cfg["position_std_m"] ** 2] * 3 + [cfg["heading_std_rad"] ** 2]
        )
        for j in range(i):
            block = g @ cross[:, 9 * j : 9 * j + 9] @ observation[j].T
            joint[rows, 4 * j : 4 * j + 4] = block
            joint[4 * j : 4 * j + 4, rows] = block.T
    chol = np.linalg.cholesky((joint + joint.T) / 2)
    # Forward substitution with all RHS together; no covariance inversion.
    rhs = np.column_stack((design, residual))
    for i in range(len(rhs)):
        rhs[i] = (rhs[i] - chol[i, :i] @ rhs[:i]) / chol[i, i]
    return rhs[:, :10], rhs[:, 10], joint


def identify(samples, cfg, *, duration_s):
    """Local GLS with full cross-time position/heading IMU covariance.

    Projection removes all nine unconstrained nuisance columns before deciding
    whether offset information exists. No bias value/prior enters this API.
    """
    selected, covariances = _preintegrate(samples, duration_s, cfg)
    force = np.asarray(samples[0].force)
    roll = math.atan2(force[1], force[2])
    pitch = math.atan2(-force[0], math.hypot(force[1], force[2]))
    q0 = quaternion_from_euler_zyx(roll, pitch, samples[0].heading)
    total_rotation = 0.0
    for _ in range(cfg["linearization_iterations"]):
        a, y, _ = _linear_system(selected, covariances, q0, cfg)
        nuisance = a[:, :9]
        projection = (
            a[:, 9] - nuisance @ np.linalg.lstsq(nuisance, a[:, 9], rcond=cfg["svd_rcond"])[0]
        )
        information = float(projection @ projection)
        reference = float(a[:, 9] @ a[:, 9])
        if information <= cfg["relative_information_floor"] * reference:
            return {
                "status": "UNOBSERVABLE",
                "bias_rad": None,
                "local_std_rad": None,
                "information_rad_minus2": information,
                "selected_samples": len(selected),
                "end_s": selected[-1][0].time_s,
            }
        parameters = np.linalg.lstsq(a, y, rcond=cfg["svd_rcond"])[0]
        correction = parameters[6:9]
        total_rotation += float(np.linalg.norm(correction))
        q0 = quaternion_multiply(rotation_increment(correction), q0)
    sigma = 1 / math.sqrt(information)
    trusted = total_rotation <= cfg["maximum_linearization_correction_rad"]
    status = (
        "SUFFICIENT_LOCAL_INFORMATION"
        if 1.96 * sigma <= cfg["maximum_local_95_halfwidth_rad"]
        else "INSUFFICIENT_INFORMATION"
    )
    if not trusted:
        status = "OUTSIDE_LOCAL_ENVELOPE"
    return {
        "status": status,
        "bias_rad": float(parameters[9]),
        "local_std_rad": sigma,
        "local_95_halfwidth_rad": 1.96 * sigma,
        "information_rad_minus2": information,
        "selected_samples": len(selected),
        "end_s": selected[-1][0].time_s,
        "total_linearization_correction_rad": total_rotation,
        "whitened_residual_rms": float(np.sqrt(np.mean((y - a @ parameters) ** 2))),
    }
