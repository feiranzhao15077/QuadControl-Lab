"""Opt-in equation preparation with the same rigid-body and wrench contracts."""

from core.dynamics.prepared_rigid_body import PreparedRigidBodyEquation
from simulation.dynamics.model import RigidBodyDynamics

MODEL = "PREPARED_SCALAR_CROSS_V1"


class PreparedRigidBodyDynamics(RigidBodyDynamics):
    def __init__(self, params):
        self.equation = PreparedRigidBodyEquation(params)

    def state_derivative(self, *, state, params, wrench):
        if params is not self.equation.params:
            return super().state_derivative(state=state, params=params, wrench=wrench)
        return self.equation.state_derivative(
            state=state, total_thrust_N=wrench.total_thrust_N, torque_body_Nm=wrench.torque_body_Nm,
            force_dist_world_N=wrench.force_dist_world_N, torque_dist_body_Nm=wrench.torque_dist_body_Nm,
        )
