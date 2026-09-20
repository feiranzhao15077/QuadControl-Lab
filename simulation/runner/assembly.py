"""Composition root for the formal actuator-to-state simulation plant.

This module connects existing authorities; it owns no physical equation:

``RotorCommand -> simulation.motors -> core.motor -> simulation.dynamics -> core.dynamics``.

The actuator update is deliberately separate from derivative evaluation. The scheduler
calls :meth:`SimulationPlant.advance_input` once per physics step, then may call
:meth:`SimulationPlant.state_derivative` several times with RK stage states while holding
the returned :class:`PlantInput` fixed.

Allocation is intentionally absent. This plant accepts a valid ``RotorCommand`` only.
An ``AllocationFailure`` has no such command, and its actuator policy remains the open
item P6-5-O-1 rather than being silently decided here.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from core.motor import RotorForces, SaturationResult, rotor_forces
from core.params import QuadParams
from core.state import QuadState
from simulation.clock import SimulationStep
from simulation.dynamics import RigidBodyDynamics
from simulation.environment import EnvironmentModelProtocol
from simulation.motors import (
    RotorCommand,
    RotorModelProtocol,
    RotorState,
    RotorStepResult,
)

__all__ = ["PlantInput", "SimulationPlant"]


def _readonly_copy(value: np.ndarray) -> np.ndarray:
    copied = np.array(np.asarray(value), copy=True)
    copied.setflags(write=False)
    return copied


def _frozen_saturation(value: SaturationResult) -> SaturationResult:
    return SaturationResult(
        command_radps2=_readonly_copy(value.command_radps2),
        clamped_radps2=_readonly_copy(value.clamped_radps2),
        clamped_low=_readonly_copy(value.clamped_low),
        clamped_high=_readonly_copy(value.clamped_high),
    )


def _frozen_rotor_forces(value: RotorForces) -> RotorForces:
    return RotorForces(
        thrust_N=_readonly_copy(value.thrust_N),
        drag_torque_Nm=_readonly_copy(value.drag_torque_Nm),
        yaw_torque_body_Nm=_readonly_copy(value.yaw_torque_body_Nm),
        total_thrust_N=float(value.total_thrust_N),
        total_yaw_torque_body_Nm=float(value.total_yaw_torque_body_Nm),
        above_omega_max=_readonly_copy(value.above_omega_max),
        below_omega_min=_readonly_copy(value.below_omega_min),
    )


@dataclass(frozen=True, slots=True)
class PlantInput:
    """Immutable actuator output held across every RK stage of one physics step."""

    rotor_step: RotorStepResult
    rotor_forces: RotorForces

    def __post_init__(self) -> None:
        frozen_step = RotorStepResult(
            state=self.rotor_step.state,
            quasi_static=bool(self.rotor_step.quasi_static),
            saturation=_frozen_saturation(self.rotor_step.saturation),
        )
        object.__setattr__(self, "rotor_step", frozen_step)
        object.__setattr__(self, "rotor_forces", _frozen_rotor_forces(self.rotor_forces))


class SimulationPlant:
    """Wire the formal rotor, force, environment and rigid-body layers together.

    ``rotor_positions_body_m`` is injected from the existing geometry authority. This
    object does not derive geometry, calculate thrust, or evaluate rigid-body equations.
    It only calls the layer that owns each operation and carries rotor state between
    discrete physics boundaries.
    """

    def __init__(
        self,
        *,
        params: QuadParams,
        rotor_model: RotorModelProtocol,
        initial_rotor_state: RotorState,
        rotor_positions_body_m: np.ndarray,
        dynamics: RigidBodyDynamics,
        environment: EnvironmentModelProtocol,
    ) -> None:
        expected_count = int(params.frame.rotor_count)
        if initial_rotor_state.rotor_count != expected_count:
            raise ValueError(
                "initial rotor count mismatch: "
                f"state={initial_rotor_state.rotor_count}, params={expected_count}"
            )
        positions = np.asarray(rotor_positions_body_m, dtype=float)
        expected_shape = (expected_count, 3)
        if positions.shape != expected_shape:
            raise ValueError(
                f"rotor_positions_body_m must have shape {expected_shape}, got {positions.shape}"
            )
        if not np.all(np.isfinite(positions)):
            raise ValueError("rotor_positions_body_m contains a non-finite component")

        self._params = params
        self._rotor_model = rotor_model
        self._rotor_state = initial_rotor_state
        self._rotor_positions = _readonly_copy(positions)
        self._dynamics = dynamics
        self._environment = environment

    @property
    def rotor_state(self) -> RotorState:
        """Current discrete actuator state, updated once per physics step."""
        return self._rotor_state

    def advance_input(
        self,
        step: SimulationStep,
        committed_state: np.ndarray,
        command: object | None,
    ) -> PlantInput:
        """Advance rotor state once and construct the held physical plant input.

        ``committed_state`` is accepted to match the scheduler's generic callback contract;
        the V1 rotor model has no state-dependent inflow model and therefore does not use
        it. An allocation failure cannot be passed as a command and is rejected without
        selecting an actuator fallback policy.
        """
        del committed_state
        if not isinstance(command, RotorCommand):
            raise TypeError(
                "SimulationPlant requires a valid RotorCommand; allocation failure "
                "actuator behaviour is unresolved (P6-5-O-1)"
            )

        rotor_step = self._rotor_model.step(
            command=command,
            state=self._rotor_state,
            params=self._params,
            dt_s=step.dt_physics_s,
        )
        mapped_forces = rotor_forces(
            rotor_step.state.rotor_speed_squared_radps2,
            self._params,
        )
        held_input = PlantInput(rotor_step=rotor_step, rotor_forces=mapped_forces)
        self._rotor_state = rotor_step.state
        return held_input

    def state_derivative(
        self,
        step: SimulationStep,
        stage_state: np.ndarray,
        plant_input: object | None,
    ) -> np.ndarray:
        """Evaluate one side-effect-free RK stage under a held :class:`PlantInput`."""
        if not isinstance(plant_input, PlantInput):
            raise TypeError("state_derivative requires the PlantInput held for this step")

        state = QuadState.from_vector(stage_state)
        environment = self._environment.forces(state=state, time_s=step.time_s)
        wrench = self._dynamics.aggregate_wrench(
            rotor_forces=plant_input.rotor_forces,
            rotor_positions_body_m=self._rotor_positions,
            environment=environment,
        )
        return self._dynamics.state_derivative(
            state=state,
            params=self._params,
            wrench=wrench,
        ).as_vector()
