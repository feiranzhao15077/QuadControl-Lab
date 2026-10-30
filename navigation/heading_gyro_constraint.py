"""Local offline gyro-bias/drift identifiability with an optional yaw reference.

Unknown constant three-axis gyro bias is a shared design parameter, never white
per-packet noise. Accelerometer bias is still assumed zero. This utility does
not alter navigation, control, certificates or any physical state.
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
from estimation.navigation.noise_covariance import right_jacobian
from navigation.heading_drift import marginal_information
from navigation.heading_observability_fullrate import preintegrate_blocks


def gyro_influence(q, force, omega, dt):
    """Derivative of the midpoint interval map with respect to measured gyro rate."""
    midpoint = rotation_from_quaternion(q) @ rotation_from_quaternion(
        rotation_increment(omega * dt / 2)
    )
    coupling = -midpoint @ skew_symmetric(force) @ right_jacobian(omega * dt / 2) * dt / 2
    result = np.zeros((9, 3))
    result[:3], result[3:6] = coupling * dt**2 / 2, coupling * dt
    result[6:9] = right_jacobian(omega * dt) * dt
    return result


def preintegrate_gyro(samples, duration, cfg):
    """Append cumulative d[p,v,right-angle]/d(corrective constant gyro bias)."""
    if not samples or samples[0].interval_s != 0:
        raise ValueError("First gyro-analysis sample must have zero integration interval")
    blocks = preintegrate_blocks(samples, duration, cfg)
    expected = {round(b[0].time_s, 9): b for b in blocks}
    p, v, q = np.zeros(3), np.zeros(3), np.array([1.0, 0.0, 0.0, 0.0])
    sensitivity, result = np.zeros((9, 3)), []
    for sample in samples:
        if sample.time_s > duration + 1e-9:
            break
        dt = sample.interval_s
        if dt:
            force, omega = (
                np.asarray(sample.delta_velocity) / dt,
                np.asarray(sample.delta_angle) / dt,
            )
            influence = gyro_influence(q, force, omega, dt)
            p, v, q, transition = propagate(p, v, q, force, omega, dt, 0.0)
            sensitivity = transition @ sensitivity - influence
        key = round(sample.time_s, 9)
        if key in expected:
            result.append((*expected[key], sensitivity.copy()))
    if len(result) != len(blocks) or abs(result[-1][0].time_s - duration) > 1e-8:
        raise ValueError("Incomplete gyro-sensitivity record")
    return result


def linear_rows(blocks, cfg, references=None, *, free_reference_drift=False, initial_q=None):
    """Raw observation rows and process blocks for dense/Markov factorization.

    Parameters: p0/v0/world-angle (9), primary b0 (1), primary endpoint drift
    (1), normalized gyro bias beta*T (3), optional free reference intercept
    (1), optional free reference drift (1). Reference noise is independent
    white only under the explicit study assumption; common IMU errors remain
    fully correlated between both yaw channels.
    """
    duration = blocks[-1][0].time_s
    if blocks[0][0].time_s != 0 or duration <= 0:
        raise ValueError("Analysis requires a complete positive-duration record from zero")
    references = {} if references is None else references
    times = {round(b[0].time_s, 9) for b in blocks}
    if not set(references).issubset(times):
        raise ValueError("Reference must be synchronous with actual raw aiding epochs")
    if free_reference_drift and not references:
        raise ValueError("Free reference drift needs actual reference measurements")
    if references and (
        len(references) < 4
        or not math.isfinite(cfg["reference_std_rad"])
        or cfg["reference_std_rad"] <= 0
        or any(
            type(value) not in (int, float) or not math.isfinite(value)
            for value in references.values()
        )
    ):
        raise ValueError("Reference record needs at least four finite-noise measurements")
    first = blocks[0][0]
    force = np.asarray(first.force)
    q0 = (
        quaternion_from_euler_zyx(
            math.atan2(force[1], force[2]),
            math.atan2(-force[0], math.hypot(force[1], force[2])),
            first.heading,
        )
        if initial_q is None
        else initial_q
    )
    rotation0 = rotation_from_quaternion(q0)
    columns = 14 + bool(references) + bool(free_reference_drift)
    rows = []
    for sample, displacement, relative_q, f, process, sensitivity in blocks:
        t = sample.time_s
        reference = references.get(round(t, 9))
        n = 4 + (reference is not None)
        q = quaternion_multiply(q0, relative_q)
        yaw, h = heading_jacobian(q)
        d = rotation0 @ displacement
        design = np.zeros((n, columns))
        design[:3, :3], design[:3, 3:6] = np.eye(3), t * np.eye(3)
        design[:3, 6:9] = -skew_symmetric(d)
        yaw_initial = h[0, 6:9] @ rotation_from_quaternion(q).T
        design[3, 6:9], design[3, 9:11] = yaw_initial, [1.0, t / duration]
        design[:3, 11:14] = rotation0 @ sensitivity[:3] / duration
        design[3, 11:14] = h[0, 6:9] @ sensitivity[6:9] / duration
        residual = np.zeros(n)
        residual[:3] = (
            np.asarray(sample.position) - d + [0.0, 0.0, 0.5 * cfg["gravity_mps2"] * t * t]
        )
        residual[3] = wrap(sample.heading - yaw)
        observation = np.zeros((n, 9))
        observation[:3, :3], observation[3, 6:9] = rotation0, h[0, 6:9]
        variances = [cfg["position_std_m"] ** 2] * 3 + [cfg["heading_std_rad"] ** 2]
        if reference is not None:
            if not math.isfinite(reference):
                raise ValueError("Nonfinite independent heading reference")
            design[4, 6:9], design[4, 11:14] = yaw_initial, design[3, 11:14]
            design[4, 14] = 1.0
            if free_reference_drift:
                design[4, 15] = t / duration
            residual[4] = wrap(reference - yaw)
            observation[4, 6:9] = h[0, 6:9]
            variances.append(cfg["reference_std_rad"] ** 2)
        rows.append((design, residual, observation, np.diag(variances), f, process))
    return rows


def whiten_rows(rows):
    columns = rows[0][0].shape[1]
    covariance, conditional = np.zeros((9, 9)), np.zeros((9, columns + 1))
    result = []
    for design, residual, observation, noise, transition, process in rows:
        covariance = transition @ covariance @ transition.T + process
        conditional = transition @ conditional
        rhs = np.column_stack((design, residual)) - observation @ conditional
        innovation = observation @ covariance @ observation.T + noise
        result.append(np.linalg.solve(np.linalg.cholesky((innovation + innovation.T) / 2), rhs))
        gain = np.linalg.solve(innovation, observation @ covariance).T
        conditional += gain @ rhs
        update = np.eye(9) - gain @ observation
        covariance = update @ covariance @ update.T + gain @ noise @ gain.T
        covariance = (covariance + covariance.T) / 2
    result = np.vstack(result)
    return result[:, :columns], result[:, columns]


def identify_gyro(
    blocks, cfg, policy, references=None, *, free_reference_drift=False, initial_q=None
):
    a, y = whiten_rows(
        linear_rows(
            blocks, cfg, references, free_reference_drift=free_reference_drift, initial_q=initial_q
        )
    )
    nuisance = np.delete(a, 10, axis=1)
    information = marginal_information(a[:, 10], nuisance, cfg)
    report = {
        "end_s": blocks[-1][0].time_s,
        "selected_samples": len(blocks),
        "reference_samples": len(references or {}),
        "free_reference_drift": free_reference_drift,
        "information_rad_minus2": information,
        "parameters": a.shape[1],
        "scope": "OFFLINE_FIRST_ORDER_LOCAL_THREE_GYRO_BIASES; KNOWN_ZERO_ACCEL_BIAS",
    }
    if not information:
        return {
            **report,
            "status": "UNOBSERVABLE_DRIFT",
            "end_change_rad": None,
            "local_std_rad": None,
            "action": "UNRESOLVED_NO_CERTIFICATE_RENEWAL",
        }
    parameters = np.linalg.lstsq(a, y, rcond=cfg["svd_rcond"])[0]
    std, change = 1 / math.sqrt(information), float(parameters[10])
    correction = float(np.linalg.norm(parameters[6:9]) + np.linalg.norm(parameters[11:14]))
    rms = float(np.sqrt(np.mean((y - a @ parameters) ** 2)))
    status = "NO_DRIFT_EVIDENCE_IN_THIS_RECORD"
    if correction > cfg["maximum_linearization_correction_rad"]:
        status = "OUTSIDE_LOCAL_ENVELOPE"
    elif rms > policy["maximum_whitened_residual_rms"]:
        status = "MODEL_RESIDUAL_REFUSED"
    elif abs(change) > policy["decision_sigma"] * std:
        status = "LOCAL_LINEAR_DRIFT_EVIDENCE"
    return {
        **report,
        "status": status,
        "end_change_rad": change,
        "local_std_rad": std,
        "standardized_change": change / std,
        "local_decision_halfwidth_rad": policy["decision_sigma"] * std,
        "estimated_gyro_bias_radps": (parameters[11:14] / report["end_s"]).tolist(),
        "local_correction_envelope_rad": correction,
        "whitened_residual_rms": rms,
        "action": "REVIEW_SOURCES_BEFORE_NEW_INDEPENDENT_CALIBRATION"
        if status == "LOCAL_LINEAR_DRIFT_EVIDENCE"
        else "UNRESOLVED_NO_CERTIFICATE_RENEWAL",
    }
