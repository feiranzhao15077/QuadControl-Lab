"""Unilateral compliant four-pad contact, evaluated as forces at each RK stage."""

from __future__ import annotations

import numpy as np

from core.state import QuadState, rotation_from_quaternion
from simulation.environment import EnvironmentForces


class CompliantGround:
    @property
    def pure_acceleration_evaluation(self) -> bool:
        return True

    def __init__(self, config: dict, mass_kg: float):
        self.config = config
        span, height = config["leg_half_span_m"], config["leg_height_m"]
        self.pads = np.array([[x * span, y * span, -height] for x in (-1, 1) for y in (-1, 1)])
        self.stiffness = config["total_stiffness_Npm"] / 4
        self.damping = (
            2 * config["damping_ratio"] * np.sqrt(config["total_stiffness_Npm"] * mass_kg) / 4
        )

    def contact(self, state: QuadState) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        rotation = rotation_from_quaternion(state.attitude_wb)
        world_offsets = self.pads @ rotation.T
        positions = state.position_world_m + world_offsets
        velocities = state.velocity_world_mps + np.cross(
            rotation @ state.angular_velocity_body_radps, world_offsets
        )
        penetration = np.maximum(0, self.config["height_m"] - positions[:, 2])
        normal = np.where(
            penetration > 0,
            np.maximum(0, self.stiffness * penetration - self.damping * velocities[:, 2]),
            0,
        )
        return penetration, normal, velocities

    def forces(self, *, state: QuadState, time_s: float) -> EnvironmentForces:
        del time_s
        if state.position_world_m[2] > self.config["height_m"] + np.linalg.norm(self.pads[0]):
            return EnvironmentForces(np.zeros(3), np.zeros(3))
        _, normal, velocities = self.contact(state)
        force = np.zeros((4, 3))
        force[:, 2] = normal
        speed = np.linalg.norm(velocities[:, :2], axis=1)
        denominator = np.maximum(speed, 1e-15)
        friction = (
            self.config["friction_coefficient"]
            * normal
            * np.tanh(speed / self.config["friction_velocity_scale_mps"])
        )
        force[:, :2] = -velocities[:, :2] * (friction / denominator)[:, None]
        rotation = rotation_from_quaternion(state.attitude_wb)
        body_forces = force @ rotation
        return EnvironmentForces(force.sum(axis=0), np.cross(self.pads, body_forces).sum(axis=0))
