"""Position/IMU-only iterative GLS rotation seed, never a prior or estimate.

The coarse V1 alignment is refined using the existing Markov innovations
factorization of correlated preintegration errors. Translation and velocity are
free. Gyro bias is zero only at this optimization starting point, as in V1;
the final joint fit still estimates unrestricted constant bias. No heading here.
"""

import numpy as np

from core.state import quaternion_multiply, rotation_from_quaternion, skew_symmetric
from estimation.navigation.filter import rotation_increment
from navigation.heading_gyro_constraint import identify_gyro, whiten_rows
from navigation.heading_position_seed import position_seed

MODEL = "POSITION_IMU_CORRELATED_GLS_SEED_V2"
MAXIMUM_ITERATIONS = 6
MAXIMUM_STEP_RAD = 0.1
CONVERGENCE_RAD = 1e-7


def position_rows(blocks, config, q):
    """Position-only rows: free p0, v0, world rotation; no zero-motion prior."""
    rotation = rotation_from_quaternion(q)
    rows = []
    for sample, displacement, _, transition, process, _ in blocks:
        t = sample.time_s
        d = rotation @ displacement
        design = np.zeros((3, 9))
        design[:, :3], design[:, 3:6] = np.eye(3), t * np.eye(3)
        design[:, 6:9] = -skew_symmetric(d)
        residual = np.asarray(sample.position) - d + [0.0, 0.0, 0.5 * config["gravity_mps2"] * t**2]
        observation = np.zeros((3, 9))
        observation[:, :3] = rotation
        noise = np.eye(3) * config["position_std_m"] ** 2
        rows.append((design, residual, observation, noise, transition, process))
    return rows


def correlated_position_seed(blocks, config):
    q, coarse = position_seed(blocks, config)
    report = {
        "model": MODEL,
        "coarse": coarse,
        "scope": "INITIAL_GUESS_ONLY_NO_ADDITIONAL_INFORMATION_OR_PRIOR",
        "heading_inputs_used": False,
        "covariance_model": "POSITION_ONLY_MARKOV_PREINTEGRATION",
        "gyro_bias_convention": "ZERO_STARTING_POINT_ONLY_FREE_BIAS_IN_FINAL_FIT",
        "maximum_iterations": MAXIMUM_ITERATIONS,
        "maximum_step_rad": MAXIMUM_STEP_RAD,
        "convergence_rad": CONVERGENCE_RAD,
        "iterations": [],
    }
    if q is None:
        return None, {**report, "status": coarse["status"]}
    report["coarse_initial_quaternion_wxyz"] = q.tolist()
    for iteration in range(MAXIMUM_ITERATIONS):
        a, y = whiten_rows(position_rows(blocks, config, q))
        parameters, _, rank, _ = np.linalg.lstsq(a, y, rcond=config["svd_rcond"])
        step = parameters[6:9]
        norm = float(np.linalg.norm(step))
        rms = float(np.sqrt(np.mean((y - a @ parameters) ** 2)))
        report["iterations"].append({"index": iteration, "step_rad": norm, "whitened_rms": rms})
        if rank != 9 or not np.isfinite(parameters).all() or not np.isfinite(rms):
            return None, {**report, "status": "UNOBSERVABLE_POSITION_INITIALIZATION"}
        if norm > MAXIMUM_STEP_RAD:
            return None, {**report, "status": "POSITION_INITIALIZATION_STEP_REFUSED"}
        if norm <= CONVERGENCE_RAD:
            report.update(
                status="SEEDED",
                initial_quaternion_wxyz=q.tolist(),
                position_only_whitened_rms=rms,
            )
            return q, report
        q = quaternion_multiply(rotation_increment(step), q)
        q /= np.linalg.norm(q)
    return None, {**report, "status": "POSITION_INITIALIZATION_NOT_CONVERGED"}


def identify_correlated_seeded(blocks, calibration, decision, references):
    initial_q, initialization = correlated_position_seed(blocks, calibration)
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
    fit["local_envelope_origin"] = "CORRELATED_POSITION_IMU_SEED_NOT_COARSE_ALIGNMENT"
    return fit
