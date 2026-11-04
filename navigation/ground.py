"""Unilateral compliant four-pad contact, evaluated as forces at each RK stage."""

from __future__ import annotations

import numpy as np

from core.state import QuadState, rotation_from_quaternion
from simulation.environment import EnvironmentForces


class CompliantGround:
    @property
    def pure_acceleration_evaluation(self) -> bool:
        return True

    def __init__(self, config: dict, mass_kg: float, *, cache_airborne: bool = False):
        self.config = config
        span, height = config["leg_half_span_m"], config["leg_height_m"]
        self.pads = np.array([[x * span, y * span, -height] for x in (-1, 1) for y in (-1, 1)])
        self.stiffness = config["total_stiffness_Npm"] / 4
        self.damping = (
            2 * config["damping_ratio"] * np.sqrt(config["total_stiffness_Npm"] * mass_kg) / 4
        )
        self._airborne_forces = None
        if cache_airborne:
            self.pads = np.frombuffer(self.pads.tobytes(), dtype=float).reshape(4, 3)
            self._pad_radius = float(np.linalg.norm(self.pads[0]))
            zeros = np.frombuffer(bytes(24), dtype=float)
            quiet = EnvironmentForces(zeros, zeros)
            object.__setattr__(quiet, "force_world_N", zeros)
            object.__setattr__(quiet, "torque_body_Nm", zeros)
            self._airborne_forces = quiet

    def definitely_airborne(self, altitude_m):
        radius = self._pad_radius if self._airborne_forces is not None else np.linalg.norm(self.pads[0])
        return altitude_m > self.config["height_m"] + radius + 1e-8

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
        radius = self._pad_radius if self._airborne_forces is not None else np.linalg.norm(self.pads[0])
        if state.position_world_m[2] > self.config["height_m"] + radius:
            return self._airborne_forces if self._airborne_forces is not None else EnvironmentForces(
                np.zeros(3), np.zeros(3)
            )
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
