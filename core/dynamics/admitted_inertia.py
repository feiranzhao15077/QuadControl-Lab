"""Admit an exact diagonal division only for bounded nonzero float64 RHS values."""

import numpy as np

from core.dynamics.prepared_rigid_body import PreparedRigidBodyEquation
from core.dynamics.rigid_body import StateDerivative
from core.state import quaternion_derivative

MODEL = "ADMITTED_DIAGONAL_INERTIA_V1"
_FLOAT = np.dtype(float)
_NORMAL = float(np.finfo(float).tiny)


def _frozen(array):
    value = np.asarray(array, dtype=float)
    return np.frombuffer(value.tobytes(), dtype=float).reshape(value.shape)


class AdmittedDiagonalSolver:
    def __init__(self, matrix):
        self.matrix = _frozen(matrix)
        self.diagonal = _frozen(np.diag(self.matrix))
        diagonal_matrix = np.diag(self.diagonal)
        self.enabled = (
            self.matrix.shape == (3, 3)
            and np.array_equal(self.matrix, diagonal_matrix)
            and bool(np.all(self.diagonal >= _NORMAL))
            and bool(np.all(self.diagonal <= 1.0))
        )
        # Exclude overflow, subnormal inputs and every zero/sign-sensitive RHS.
        self.maximum = tuple(float(value * (np.finfo(float).max / 4)) for value in self.diagonal)

    def __call__(self, matrix, rhs):
        if (
            self.enabled
            and matrix is self.matrix
            and matrix.shape == (3, 3)
            and matrix.dtype == _FLOAT
            and type(rhs) is np.ndarray
            and rhs.shape == (3,)
            and rhs.dtype == _FLOAT
        ):
            x, y, z = rhs
            if (
                _NORMAL < abs(x) < self.maximum[0]
                and _NORMAL < abs(y) < self.maximum[1]
                and _NORMAL < abs(z) < self.maximum[2]
            ):
                return rhs / self.diagonal
        return np.linalg.solve(matrix, rhs)


class AdmittedInertiaEquation(PreparedRigidBodyEquation):
    def __init__(self, params):
        super().__init__(params)
        self.angular_solver = AdmittedDiagonalSolver(self.inertia)
        self.inertia = self.angular_solver.matrix

    def state_derivative(
        self,
        *,
        state,
        total_thrust_N,
        torque_body_Nm,
        force_dist_world_N=None,
        torque_dist_body_Nm=None,
    ):
        omega = state.angular_velocity_body_radps
        force = total_thrust_N * state.rotation_wb[:, 2] + self.gravity_force_world_N
        if force_dist_world_N is not None:
            force = force + np.asarray(force_dist_world_N, dtype=float)
        torque = np.asarray(torque_body_Nm, dtype=float)
        if torque_dist_body_Nm is not None:
            torque = torque + np.asarray(torque_dist_body_Nm, dtype=float)
        momentum = self.inertia @ omega
        # Keep the multiply/subtract order of np.cross for float64 vectors.
        gyroscopic = np.array(
            [
                omega[1] * momentum[2] - omega[2] * momentum[1],
                omega[2] * momentum[0] - omega[0] * momentum[2],
                omega[0] * momentum[1] - omega[1] * momentum[0],
            ]
        )
        angular_acceleration = self.angular_solver(self.inertia, torque - gyroscopic)
        return StateDerivative(
            position_dot_world_mps=state.velocity_world_mps,
            velocity_dot_world_mps2=force / self.mass_kg,
            attitude_dot_wb_per_s=quaternion_derivative(state.attitude_wb, omega),
            angular_velocity_dot_body_radps2=angular_acceleration,
        )

