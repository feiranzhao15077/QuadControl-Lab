"""Offline local linear heading-drift evidence, never a controller or calibrator.

Unknown initial p/v/attitude and constant heading offset are marginalized.
Known-zero IMU biases remain an explicit assumption. No previous certificate,
truth, filter output, NIS or injected error is accepted by this analysis API.
"""

import math

import numpy as np

from core.state import quaternion_from_euler_zyx, quaternion_multiply
from estimation.navigation.filter import rotation_increment
from navigation.heading_observability_fullrate import preintegrate_blocks, whiten_system


def marginal_information(target, nuisance, cfg):
    projection = target - nuisance @ np.linalg.lstsq(nuisance, target, rcond=cfg["svd_rcond"])[0]
    information = float(projection @ projection)
    reference = float(target @ target)
    return information if information > cfg["relative_information_floor"] * reference else 0.0


def identify_blocks(selected, cfg, policy):
    """Selected blocks must come only from raw sensor preintegration, starting at zero."""
    if not selected or selected[0][0].time_s != 0 or selected[-1][0].time_s <= 0:
        raise ValueError("Drift record must begin at zero and have positive duration")
    duration = selected[-1][0].time_s
    sample = selected[0][0]
    force = np.asarray(sample.force)
    q0 = quaternion_from_euler_zyx(
        math.atan2(force[1], force[2]),
        math.atan2(-force[0], math.hypot(force[1], force[2])),
        sample.heading,
    )
    total_rotation = 0.0
    for _ in range(cfg["linearization_iterations"]):
        a, y = whiten_system(selected, q0, cfg, drift_duration_s=duration)
        information = marginal_information(a[:, 10], a[:, :10], cfg)
        if not information:
            return {
                "status": "UNOBSERVABLE_DRIFT",
                "end_s": duration,
                "selected_samples": len(selected),
                "end_change_rad": None,
                "local_std_rad": None,
                "action": "UNRESOLVED_NO_CERTIFICATE_RENEWAL",
            }
        parameters = np.linalg.lstsq(a, y, rcond=cfg["svd_rcond"])[0]
        correction = parameters[6:9]
        total_rotation += float(np.linalg.norm(correction))
        q0 = quaternion_multiply(rotation_increment(correction), q0)
    std, change = 1 / math.sqrt(information), float(parameters[10])
    rms = float(np.sqrt(np.mean((y - a @ parameters) ** 2)))
    intercept_info = marginal_information(a[:, 9], np.column_stack((a[:, :9], a[:, 10])), cfg)
    status = "NO_DRIFT_EVIDENCE_IN_THIS_RECORD"
    if total_rotation > cfg["maximum_linearization_correction_rad"]:
        status = "OUTSIDE_LOCAL_ENVELOPE"
    elif rms > policy["maximum_whitened_residual_rms"]:
        status = "MODEL_RESIDUAL_REFUSED"
    elif abs(change) > policy["decision_sigma"] * std:
        status = "LOCAL_LINEAR_DRIFT_EVIDENCE"
    return {
        "status": status,
        "end_s": duration,
        "selected_samples": len(selected),
        "end_change_rad": change,
        "rate_radps": change / duration,
        "local_std_rad": std,
        "local_rate_std_radps": std / duration,
        "standardized_change": change / std,
        "decision_sigma": policy["decision_sigma"],
        "local_decision_halfwidth_rad": policy["decision_sigma"] * std,
        "information_rad_minus2": information,
        "constant_offset_observable": bool(intercept_info),
        "constant_offset_local_std_rad": 1 / math.sqrt(intercept_info) if intercept_info else None,
        "total_linearization_correction_rad": total_rotation,
        "whitened_residual_rms": rms,
        "action": (
            "REVIEW_SENSOR_AND_REQUIRE_NEW_INDEPENDENT_CALIBRATION_BEFORE_NEXT_USE"
            if status == "LOCAL_LINEAR_DRIFT_EVIDENCE"
            else "UNRESOLVED_NO_CERTIFICATE_RENEWAL"
        ),
    }


def identify_drift(samples, cfg, policy, *, duration_s):
    if not samples or samples[-1].time_s < duration_s - 1e-9:
        raise ValueError("Incomplete drift record")
    selected = preintegrate_blocks(samples, duration_s, cfg)
    if abs(selected[-1][0].time_s - duration_s) > 1e-8:
        raise ValueError("Drift window must end on an actual aiding measurement")
    return identify_blocks(selected, cfg, policy)
