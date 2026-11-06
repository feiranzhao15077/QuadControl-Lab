"""The diagonal shortcut preserves the original solver, including fallback signs."""

import numpy as np
import pytest

from core.dynamics.rigid_body import inertia_tensor_body_kgm2
from core.params import load_params
from simulation.dynamics.admitted_inertia import AdmittedDiagonalSolver


def test_bounded_nonzero_vectors_match_solver_bytes():
    matrix = inertia_tensor_body_kgm2(load_params("configs/quad_params.yaml"))
    solver = AdmittedDiagonalSolver(matrix)
    assert solver.enabled
    rng = np.random.default_rng(20261106)
    for scale in (1.0, 1e-300, 1e200, 1e-15):
        for rhs in rng.normal(size=(512, 3)) * scale:
            assert solver(solver.matrix, rhs).tobytes() == np.linalg.solve(matrix, rhs).tobytes()
    for value in (solver.matrix, solver.diagonal):
        with pytest.raises(ValueError):
            value.setflags(write=True)


@pytest.mark.parametrize(
    "rhs",
    [
        [0.0, -0.0, 0.0],
        [1.0, -0.0, 2.0],
        [1e-320, 1.0, 1.0],
        [np.inf, 1.0, 1.0],
        [np.nan, 1.0, 1.0],
        [1e308, 1.0, 1.0],
    ],
)
def test_zero_extreme_nonfinite_and_subnormal_rhs_use_original(monkeypatch, rhs):
    matrix = np.diag([0.007, 0.008, 0.014])
    solver = AdmittedDiagonalSolver(matrix)
    vector = np.array(rhs)
    original = np.linalg.solve
    calls = []

    def observe(a, b):
        calls.append((a, b))
        return original(a, b)

    monkeypatch.setattr(np.linalg, "solve", observe)
    with np.errstate(all="ignore"):
        assert solver(solver.matrix, vector).tobytes() == original(matrix, vector).tobytes()
    assert len(calls) == 1


def test_normal_inputs_use_division_and_other_matrices_retain_general_solver(monkeypatch):
    original = np.linalg.solve
    rhs = np.array([1.0, -2.0, 3.0])
    solver = AdmittedDiagonalSolver(np.diag([0.007, 0.008, 0.014]))
    expected = original(solver.matrix, rhs)

    def reject(*args):
        raise AssertionError("general solver called")

    monkeypatch.setattr(np.linalg, "solve", reject)
    assert solver(solver.matrix, rhs).tobytes() == expected.tobytes()
    with pytest.raises(AssertionError):
        solver(solver.matrix.copy(), rhs)
    monkeypatch.setattr(np.linalg, "solve", original)
    for matrix in (
        np.array([[1.0, 0.1, 0.0], [0.1, 2.0, 0.0], [0.0, 0.0, 3.0]]),
        np.diag([0.0, 1.0, 1.0]),
        np.diag([-1.0, 1.0, 1.0]),
        np.diag([2.0, 3.0, 4.0]),
    ):
        other = AdmittedDiagonalSolver(matrix)
        assert not other.enabled
        if np.linalg.det(matrix) == 0:
            with pytest.raises(np.linalg.LinAlgError):
                other(other.matrix, rhs)
        else:
            assert other(other.matrix, rhs).tobytes() == original(matrix, rhs).tobytes()


def test_inertia_viewer_option_is_explicit_and_has_distinct_identity():
    from visualization.live_autonomy import LiveAutonomyFlight

    with pytest.raises(ValueError, match=r"requires the 1\.0"):
        LiveAutonomyFlight("forest_l1_medium", prepared_inertia=True)
    old = LiveAutonomyFlight("forest_l1_medium", curve_speed_100=True, reuse_depth_crosses=True)
    new = LiveAutonomyFlight("forest_l1_medium", curve_speed_100=True, prepared_inertia=True)
    assert not old.prepared_inertia and new.prepared_inertia
    assert new.reuse_depth_crosses and new.prepared_state_imu
    assert old.configuration_sha256 != new.configuration_sha256
