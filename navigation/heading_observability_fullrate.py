"""Markov innovation whitening of the same offline local GLS at full aid rate.

This is an analysis utility, not an online navigation/control estimator.
"""

import math

import numpy as np

from core.state import (
    quaternion_from_euler_zyx,
    quaternion_multiply,
    rotation_from_quaternion,
    skew_symmetric,
)
from estimation.navigation.filter import heading_jacobian, propagate, rotation_increment, wrap
from estimation.navigation.noise_covariance import interval_covariance


def preintegrate_blocks(samples, duration_s, cfg):
    p, v, q = np.zeros(3), np.zeros(3), np.array([1.0, 0.0, 0.0, 0.0])
    block_f, block_q = np.eye(9), np.zeros((9, 9))
    selected = []
    previous = samples[0].time_s
    if previous != 0:
        raise ValueError("Record must begin at zero")
    for index, sample in enumerate(samples):
        t = sample.time_s
        if t > duration_s + 1e-9:
            break
        values = [t, sample.interval_s, *sample.force]
        if len(sample.force) != 3:
            raise ValueError("Invalid force")
        if index:
            dt = t - previous
            if not 0 < dt <= 0.010000001 or abs(dt - sample.interval_s) > 1e-9:
                raise ValueError("Missing or inconsistent IMU interval")
            if sample.delta_angle is None or sample.delta_velocity is None:
                raise ValueError("Missing interval IMU")
            values.extend((*sample.delta_angle, *sample.delta_velocity))
            if not np.all(np.isfinite(values)):
                raise ValueError("Nonfinite IMU")
            force, omega = (
                np.asarray(sample.delta_velocity) / dt,
                np.asarray(sample.delta_angle) / dt,
            )
            noise = interval_covariance(
                q, force, omega, dt, cfg["accel_density"], cfg["gyro_density"]
            )
            p, v, q, transition = propagate(p, v, q, force, omega, dt, 0.0)
            block_q = transition @ block_q @ transition.T + noise
            block_f = transition @ block_f
        if not np.all(np.isfinite(values)):
            raise ValueError("Nonfinite IMU")
        previous = t
        if abs(t / cfg["sample_period_s"] - round(t / cfg["sample_period_s"])) > 1e-8:
            continue
        if sample.position is None or sample.heading is None:
            raise ValueError("Selected aid missing; no interpolation or source switch")
        if len(sample.position) != 3 or not np.all(np.isfinite([*sample.position, sample.heading])):
            raise ValueError("Invalid aiding measurement")
        selected.append((sample, p.copy(), q.copy(), block_f, block_q))
        block_f, block_q = np.eye(9), np.zeros((9, 9))
    if len(selected) < 4:
        raise ValueError("Too few aiding measurements")
    return selected


def whiten_system(selected, q0, cfg, *, drift_duration_s=None):
    """Block Kalman innovations factor the dense joint covariance exactly.

    Default: eleven RHS (ten design columns and one observed residual).
    An opt-in offline drift column adds t/T for endpoint heading change.
    Zero initial process error is a preintegration identity, not an attitude prior;
    unknown initial attitude remains three unconstrained design columns.
    """
    if drift_duration_s is not None and (
        not math.isfinite(drift_duration_s) or drift_duration_s <= 0
    ):
        raise ValueError("Drift normalization duration must be positive and finite")
    columns = 10 if drift_duration_s is None else 11
    covariance, conditional = np.zeros((9, 9)), np.zeros((9, columns + 1))
    r = np.diag([cfg["position_std_m"] ** 2] * 3 + [cfg["heading_std_rad"] ** 2])
    rotation0 = rotation_from_quaternion(q0)
    whitened = []
    for sample, displacement, relative_q, f, process in selected:
        covariance = f @ covariance @ f.T + process
        conditional = f @ conditional
        q = quaternion_multiply(q0, relative_q)
        yaw, h = heading_jacobian(q)
        rotation = rotation_from_quaternion(q)
        d, t = rotation0 @ displacement, sample.time_s
        rhs = np.zeros((4, columns + 1))
        rhs[:3, :3] = np.eye(3)
        rhs[:3, 3:6] = t * np.eye(3)
        rhs[:3, 6:9] = -skew_symmetric(d)
        rhs[3, 6:9] = h[0, 6:9] @ rotation.T
        rhs[3, 9] = 1.0
        if drift_duration_s is not None:
            rhs[3, 10] = t / drift_duration_s
        rhs[:3, columns] = (
            np.asarray(sample.position)
            - d
            + np.array([0.0, 0.0, 0.5 * cfg["gravity_mps2"] * t * t])
        )
        rhs[3, columns] = wrap(sample.heading - yaw)
        g = np.zeros((4, 9))
        g[:3, :3], g[3, 6:9] = rotation0, h[0, 6:9]
        innovation = rhs - g @ conditional
        s = g @ covariance @ g.T + r
        chol = np.linalg.cholesky((s + s.T) / 2)
        whitened.append(np.linalg.solve(chol, innovation))
        gain = np.linalg.solve(s, g @ covariance).T
        conditional += gain @ innovation
        update = np.eye(9) - gain @ g
        covariance = update @ covariance @ update.T + gain @ r @ gain.T
        covariance = (covariance + covariance.T) / 2
    result = np.vstack(whitened)
    return result[:, :columns], result[:, columns]


def identify_fullrate(samples, cfg, *, duration_s):
    selected = preintegrate_blocks(samples, duration_s, cfg)
    force = np.asarray(samples[0].force)
    q0 = quaternion_from_euler_zyx(
        math.atan2(force[1], force[2]),
        math.atan2(-force[0], math.hypot(force[1], force[2])),
        samples[0].heading,
    )
    total_rotation = 0.0
    for _ in range(cfg["linearization_iterations"]):
        a, y = whiten_system(selected, q0, cfg)
        nuisance = a[:, :9]
        projection = (
            a[:, 9] - nuisance @ np.linalg.lstsq(nuisance, a[:, 9], rcond=cfg["svd_rcond"])[0]
        )
        information, reference = float(projection @ projection), float(a[:, 9] @ a[:, 9])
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
    status = (
        "SUFFICIENT_LOCAL_INFORMATION"
        if 1.96 * sigma <= cfg["maximum_local_95_halfwidth_rad"]
        else "INSUFFICIENT_INFORMATION"
    )
    if total_rotation > cfg["maximum_linearization_correction_rad"]:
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
