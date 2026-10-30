"""Independent geometry, covariance and refusal checks for the optional GLS seed."""

from dataclasses import replace

import numpy as np
import pytest

from core.state import quaternion_from_euler_zyx, quaternion_multiply, rotation_from_quaternion
from estimation.navigation.filter import rotation_increment
from navigation import heading_position_gls_seed as seed
from navigation.heading_gyro_constraint import whiten_rows
from navigation.heading_shadow import CORRELATED_POSITION_MODEL, compute_heading_window
from tests.unit.test_heading_position_physical import fixture as audit_fixture
from tests.unit.test_heading_position_seed import fixture, geometric_blocks
from tests.unit.test_heading_shadow import settings
from tools.accept_heading_position_physical import monitor_checks


def blocks(angles=(0.25, -0.3, 1.4), offset=(100, -50, 2), velocity=(3, 4, 1)):
    rotation = rotation_from_quaternion(quaternion_from_euler_zyx(*angles))
    result = []
    for sample, displacement, *_ in geometric_blocks(rotation, offset=offset, velocity=velocity):
        result.append((sample, displacement, None, np.eye(9), np.eye(9) * 1e-8, np.zeros((9, 3))))
    return result, rotation


@pytest.mark.parametrize("angles", [(0, 0, 0), (0.25, -0.3, 1.4), (-0.4, 0.2, -2.1)])
def test_free_translation_velocity_and_proper_rotation(angles):
    cfg = settings()["monitor"]["calibration"]
    b, rotation = blocks(angles)
    q, report = seed.correlated_position_seed(b, cfg)
    assert report["status"] == "SEEDED"
    np.testing.assert_allclose(rotation_from_quaternion(q), rotation, atol=1e-10)
    changed, _ = blocks(angles, (-500, 200, 10), (-9, 20, -3))
    other, _ = seed.correlated_position_seed(changed, cfg)
    np.testing.assert_allclose(
        rotation_from_quaternion(q), rotation_from_quaternion(other), atol=1e-10
    )


def test_initializer_never_consumes_heading_reference_or_first_force():
    cfg = settings()["monitor"]["calibration"]
    b, _ = blocks()
    q, _ = seed.correlated_position_seed(b, cfg)
    changed = [(replace(s, heading=float("nan"), force=(100, -50, 0)), *rest) for s, *rest in b]
    other, report = seed.correlated_position_seed(changed, cfg)
    np.testing.assert_array_equal(q, other)
    assert not report["heading_inputs_used"]


def test_position_rotation_jacobian_matches_independent_finite_difference():
    b, _ = blocks()
    cfg = settings()["monitor"]["calibration"]
    q = quaternion_from_euler_zyx(0.2, -0.1, 0.4)
    design = seed.position_rows(b, cfg, q)[33][0]
    displacement = b[33][1]
    for axis in range(3):
        delta = np.eye(3)[axis] * 1e-7
        plus = quaternion_multiply(rotation_increment(delta), q)
        minus = quaternion_multiply(rotation_increment(-delta), q)
        derivative = (
            rotation_from_quaternion(plus) @ displacement
            - rotation_from_quaternion(minus) @ displacement
        ) / 2e-7
        np.testing.assert_allclose(design[:, 6 + axis], derivative, atol=1e-6)


def test_position_whitening_matches_dense_shared_process_covariance():
    cfg = settings()["monitor"]["calibration"]
    b, _ = blocks()
    b = b[::60]
    q = quaternion_from_euler_zyx(0.1, 0.2, 0.3)
    rows = seed.position_rows(b, cfg, q)
    n = len(rows)
    dense = np.zeros((3 * n, 3 * n))
    # Identity transitions in this independent fixture give a shared random walk.
    for i in range(n):
        for j in range(n):
            shared = sum((b[k][4] for k in range(min(i, j) + 1)), np.zeros((9, 9)))
            dense[3 * i : 3 * i + 3, 3 * j : 3 * j + 3] = rows[i][2] @ shared @ rows[j][2].T
            if i == j:
                dense[3 * i : 3 * i + 3, 3 * j : 3 * j + 3] += rows[i][3]
    raw_a, raw_y = np.vstack([r[0] for r in rows]), np.concatenate([r[1] for r in rows])
    reference_a = np.linalg.solve(np.linalg.cholesky(dense), raw_a)
    reference_y = np.linalg.solve(np.linalg.cholesky(dense), raw_y)
    a, y = whiten_rows(rows)
    np.testing.assert_allclose(a.T @ a, reference_a.T @ reference_a, rtol=1e-10, atol=1e-7)
    np.testing.assert_allclose(a.T @ y, reference_a.T @ reference_y, rtol=1e-10, atol=1e-6)


def test_nonconvergence_returns_no_seed_and_never_uses_last_iterate(monkeypatch):
    cfg = settings()["monitor"]["calibration"]
    b, _ = blocks((0, 0, 0))
    monkeypatch.setattr(seed, "MAXIMUM_ITERATIONS", 1)
    monkeypatch.setattr(
        seed,
        "position_seed",
        lambda *_: (quaternion_from_euler_zyx(0, 0, 0.07), {"status": "SEEDED"}),
    )
    q, report = seed.correlated_position_seed(b, cfg)
    assert q is None and report["status"] == "POSITION_INITIALIZATION_NOT_CONVERGED"


def test_weak_motion_preserves_old_excitation_refusal():
    cfg = settings()["monitor"]["calibration"]
    b, _ = blocks((0, 0, 0))
    weak = []
    for s, *rest in b:
        rest[0] = np.array([0, 0, 0.5 * cfg["gravity_mps2"] * s.time_s**2])
        weak.append((replace(s, position=(3 + s.time_s, -2, 2)), *rest))
    q, report = seed.correlated_position_seed(weak, cfg)
    assert q is None and report["status"] == "INSUFFICIENT_CURVATURE_EXCITATION"


def test_explicit_new_mode_keeps_final_gates_and_unknown_bias_fit():
    cfg, samples, refs = fixture()
    cfg["model"] = CORRELATED_POSITION_MODEL
    fit, _ = compute_heading_window(cfg, samples, refs, 0)
    assert fit["status"] == "NO_DRIFT_EVIDENCE_IN_THIS_RECORD"
    assert fit["initialization"]["model"] == seed.MODEL
    assert fit["local_correction_envelope_rad"] <= 0.02
    assert "estimated_gyro_bias_radps" in fit
    assert fit["parameters"] == 15


@pytest.mark.parametrize("bad", [None, "legacy_origin", "used_heading", "not_converged"])
def test_new_mode_audit_uses_its_declared_center_and_keeps_all_numeric_guards(bad):
    events, report, log, task = audit_fixture()
    task["heading_shadow"]["monitor"]["model"] = CORRELATED_POSITION_MODEL
    for event in events:
        if event.get("event") != "RESULT_ACCEPTED":
            continue
        fit = event["identification"]
        fit["initialization"].update(
            model=seed.MODEL,
            heading_inputs_used=False,
            gyro_bias_convention="ZERO_STARTING_POINT_ONLY_FREE_BIAS_IN_FINAL_FIT",
            iterations=[{"step_rad": 1e-8}],
        )
        fit["local_envelope_origin"] = "CORRELATED_POSITION_IMU_SEED_NOT_COARSE_ALIGNMENT"
    fit = events[0]["identification"]
    if bad == "legacy_origin":
        fit["local_envelope_origin"] = "POSITION_IMU_SEED_NOT_FIRST_PACKET_ACCELEROMETER"
    elif bad == "used_heading":
        fit["initialization"]["heading_inputs_used"] = True
    elif bad == "not_converged":
        fit["initialization"]["iterations"][-1]["step_rad"] = 1e-5
    assert all(monitor_checks(events, report, log, task, 133).values()) == (bad is None)
