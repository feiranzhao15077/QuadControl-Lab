"""Prepared constants and three-component algebra for the frozen state equation."""

import numpy as np

from core.dynamics.rigid_body import StateDerivative, inertia_tensor_body_kgm2
from core.state import quaternion_derivative


class PreparedRigidBodyEquation:
    def __init__(self, params):
        self.params = params
        self.mass_kg = params.body.mass_kg
        self.inertia = inertia_tensor_body_kgm2(params)
        self.inertia.setflags(write=False)
        gravity_world = np.array([0., 0., -1.]) * params.environment.gravity_mps2
        self.gravity_force_world_N = self.mass_kg * gravity_world
        self.gravity_force_world_N.setflags(write=False)

    def state_derivative(self, *, state, total_thrust_N, torque_body_Nm,
                         force_dist_world_N=None, torque_dist_body_Nm=None):
        omega = state.angular_velocity_body_radps
        force = total_thrust_N * state.rotation_wb[:, 2] + self.gravity_force_world_N
        if force_dist_world_N is not None:
            force = force + np.asarray(force_dist_world_N, dtype=float)
        torque = np.asarray(torque_body_Nm, dtype=float)
        if torque_dist_body_Nm is not None:
            torque = torque + np.asarray(torque_dist_body_Nm, dtype=float)
        momentum = self.inertia @ omega
        # Keep the multiply/subtract order of np.cross for float64 vectors.
        gyroscopic = np.array([
            omega[1] * momentum[2] - omega[2] * momentum[1],
            omega[2] * momentum[0] - omega[0] * momentum[2],
            omega[0] * momentum[1] - omega[1] * momentum[0],
        ])
        angular_acceleration = np.linalg.solve(self.inertia, torque - gyroscopic)
        return StateDerivative(
            position_dot_world_mps=state.velocity_world_mps,
            velocity_dot_world_mps2=force / self.mass_kg,
            attitude_dot_wb_per_s=quaternion_derivative(state.attitude_wb, omega),
            angular_velocity_dot_body_radps2=angular_acceleration,
        )
