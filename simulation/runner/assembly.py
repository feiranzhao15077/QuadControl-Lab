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

from dataclasses import dataclass, replace

import numpy as np

from core.motor import (
    RotorForces,
    SaturationResult,
    rotor_forces,
    saturate_rotor_speed_squared,
)
from core.params import QuadParams
from core.state import QuadState
from simulation.clock import SimulationStep
from simulation.dynamics import RigidBodyDynamics
from simulation.environment import (
    EnvironmentForces,
    EnvironmentModelProtocol,
    NoDisturbance,
    PureAccelerationEnvironment,
)
from simulation.motors import (
    RotorCommand,
    RotorModelProtocol,
    RotorState,
    RotorStepResult,
)

__all__ = ["PlantInput", "SimulationPlant"]


def _readonly_copy(value: np.ndarray) -> np.ndarray:
    array = np.asarray(value)
    return np.frombuffer(array.tobytes(), dtype=array.dtype).reshape(array.shape)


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
    source_step_index: int

    def __post_init__(self) -> None:
        if type(self.source_step_index) is not int or self.source_step_index < -1:
            raise ValueError("PlantInput source step must be -1 or a non-negative int")
        frozen_step = RotorStepResult(
            state=RotorState(self.rotor_step.state.rotor_speed_radps),
            quasi_static=bool(self.rotor_step.quasi_static),
            saturation=_frozen_saturation(self.rotor_step.saturation),
        )
        object.__setattr__(self, "rotor_step", frozen_step)
        object.__setattr__(self, "rotor_forces", _frozen_rotor_forces(self.rotor_forces))


class _SharedStageState(QuadState):
    """One immutable stage with a lazily derived rotation for both consumers."""

    __slots__ = ("_stage_rotation",)

    @property
    def rotation_wb(self):
        rotation = getattr(self, "_stage_rotation", None)
        if rotation is None:
            rotation = _readonly_copy(super().rotation_wb)
            object.__setattr__(self, "_stage_rotation", rotation)
        return rotation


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
        prepared_rotor_wrench: bool = False,
        compact_stage_state: bool = False,
        prepared_stage_state: bool = False,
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
        self._initial_rotor_state = initial_rotor_state
        self._rotor_state = initial_rotor_state
        self._input_advanced = False
        self._rotor_positions = _readonly_copy(positions)
        self._dynamics = dynamics
        self._environment = environment
        from simulation.dynamics.prepared import PreparedRigidBodyDynamics
        from simulation.dynamics.admitted_inertia import AdmittedInertiaDynamics
        if prepared_rotor_wrench and type(dynamics) not in (
                RigidBodyDynamics, PreparedRigidBodyDynamics, AdmittedInertiaDynamics):
            raise TypeError("Prepared rotor wrench requires the formal RigidBodyDynamics")
        self._prepared_rotor_wrench = prepared_rotor_wrench
        self._last_wrench = None
        self._stage_state = QuadState.from_vector_compact if compact_stage_state else QuadState.from_vector
        self._shared_stage_state = _SharedStageState._compact_snapshot
        if prepared_stage_state:
            if not compact_stage_state:
                raise ValueError("Prepared stage state requires compact stage execution")
            from simulation.runner.prepared_state import PreparedStageState
            self._shared_stage_state = PreparedStageState._compact_snapshot

    @property
    def rotor_state(self) -> RotorState:
        """Current discrete actuator state, updated once per physics step."""
        return self._rotor_state

    def require_pure_acceleration_environment(self) -> None:
        """Admit only the stateless, RNG-free V1 environment for Phase 1 sensing.

        The general environment protocol does not promise a pure ``forces`` call.
        Exact type admission also rejects subclasses that override it with side effects.
        """
        if (
            type(self._environment) is not NoDisturbance
            or not isinstance(self._environment, PureAccelerationEnvironment)
            or not self._environment.pure_acceleration_evaluation
        ):
            raise TypeError(
                "Phase 1 acceleration evaluation requires exact NoDisturbance"
            )

    def initial_input(self) -> PlantInput:
        """Pure snapshot of the configured rotor state for the ``t_0`` sensor.

        The ``RotorStepResult`` is a structural snapshot, not an actuator step:
        neither the rotor model nor a controller is called. Out-of-window initial
        speeds fail instead of being silently clamped into a different state.
        """
        if self._input_advanced:
            raise ValueError("initial PlantInput requires a fresh SimulationPlant")
        speeds_squared = self._initial_rotor_state.rotor_speed_squared_radps2
        saturation = saturate_rotor_speed_squared(speeds_squared, self._params)
        if saturation.was_limited:
            raise ValueError("initial rotor state is outside the motor speed window")
        snapshot = RotorStepResult(
            state=self._initial_rotor_state,
            quasi_static=self._rotor_model.tau_m_s == 0.0,
            saturation=saturation,
        )
        return PlantInput(
            rotor_step=snapshot,
            rotor_forces=rotor_forces(speeds_squared, self._params),
            source_step_index=-1,
        )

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
        held_input = PlantInput(
            rotor_step=rotor_step,
            rotor_forces=mapped_forces,
            source_step_index=step.step_index,
        )
        self._rotor_state = rotor_step.state
        self._input_advanced = True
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

        state = self._stage_state(stage_state)
        return self._derivative_for_state(step, state, plant_input)

    def derivative_and_stage(self, step, stage_state, plant_input):
        """Evaluate the same dynamics and return the stage to the IMU quadrature."""
        if not isinstance(plant_input, PlantInput):
            raise TypeError("state_derivative requires the PlantInput held for this step")
        state = self._shared_stage_state(stage_state)
        return self._derivative_for_state(step, state, plant_input), state

    def _derivative_for_state(self, step, state, plant_input):
        environment = self._environment.forces(state=state, time_s=step.time_s)
        wrench = self._wrench(plant_input, environment)
        return self._dynamics.state_derivative(
            state=state,
            params=self._params,
            wrench=wrench,
        ).as_vector()

    def _wrench(self, plant_input, environment):
        if not self._prepared_rotor_wrench:
            return self._dynamics.aggregate_wrench(
                rotor_forces=plant_input.rotor_forces,
                rotor_positions_body_m=self._rotor_positions,
                environment=environment,
            )
        cached = self._last_wrench
        if cached is None or cached[0] is not plant_input:
            wrench = self._dynamics.aggregate_wrench(
                rotor_forces=plant_input.rotor_forces,
                rotor_positions_body_m=self._rotor_positions,
                environment=_ZERO_ENVIRONMENT,
            )
            self._last_wrench = (plant_input, wrench)
        else:
            wrench = cached[1]
        # Check the actual bits so negative zero is preserved with ground contact too.
        if not (environment.force_world_N.view(np.uint64).any()
                or environment.torque_body_Nm.view(np.uint64).any()):
            return wrench
        return replace(wrench, force_dist_world_N=environment.force_world_N,
                       torque_dist_body_Nm=environment.torque_body_Nm)


_ZERO_ENVIRONMENT = EnvironmentForces(np.zeros(3), np.zeros(3))
