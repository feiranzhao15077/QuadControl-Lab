"""Opt-in owned RK4 quadrature buffers; preserve stage order and matrix products."""

import numpy as np

from navigation.sensing import EstimatedNavigationStream

MODEL = "PREPARED_STATE_AND_IMU_V1"
_WEIGHTS = np.frombuffer((np.array([1.0, 2.0, 2.0, 1.0]) / 6).tobytes(), dtype=float)


class PreparedNavigationStream(EstimatedNavigationStream):
    def __init__(self, **kwargs):
        if kwargs.get("share_rk_stage") is not True:
            raise ValueError("Prepared IMU requires shared RK stages")
        super().__init__(**kwargs)
        self._stage_force = np.empty((4, 3), dtype=float)
        self._stage_omega = np.empty((4, 3), dtype=float)

    def dynamics(self, step, stage_state, plant_input):
        if plant_input.source_step_index != step.step_index:
            raise ValueError("IMU quadrature requires the current held plant input")
        if self.quadrature and self.quadrature_index != step.step_index:
            raise ValueError("Incomplete IMU quadrature at a physics boundary")
        self.quadrature_index = step.step_index
        derivative, state = self.plant.derivative_and_stage(step, stage_state, plant_input)
        index = len(self.quadrature)
        self._stage_force[index] = state.rotation_wb.T @ (derivative[3:6] - self.gravity_world)
        self._stage_omega[index] = state.angular_velocity_body_radps
        self.quadrature.append(index)
        if len(self.quadrature) == 4:
            self.delta_velocity += step.dt_physics_s * _WEIGHTS @ self._stage_force
            self.delta_angle += step.dt_physics_s * _WEIGHTS @ self._stage_omega
            self.integrated_dt += step.dt_physics_s
            self.last_integrated_index = step.step_index
            self.quadrature.clear()
        return derivative
