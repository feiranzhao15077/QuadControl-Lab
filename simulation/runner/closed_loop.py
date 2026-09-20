"""Minimal V1 closed-loop assembly for the formal simulation stack.

This module closes already-approved boundaries without owning their behaviour::

    committed state -> IDEAL_BENCHMARK observation -> observation adapter
        -> controller pipeline -> mixer -> actuator policy -> simulation plant

The benchmark observation is explicit provenance, not a sensor or estimator.  The
attitude reference and collective thrust are injected constants for the complete run.
All control, allocation, actuator, motor and rigid-body calculations remain in their
existing owners; this runner only connects callbacks and delegates time to
``SimulationRunner`` / ``SimulationClock``.
"""

from __future__ import annotations

from collections.abc import Callable
from dataclasses import dataclass
from math import isfinite
from typing import Any, Protocol, cast

import numpy as np

from controllers.pipeline import ControllerPipeline, ControlStep
from controllers.reference import AllocationFeedback, AttitudeReference
from core.params import QuadParams
from core.state import QuadState
from simulation.clock import SimulationStep
from simulation.motors import RotorCommand
from simulation.runner.assembly import PlantInput, SimulationPlant
from simulation.runner.model import SimulationLog, SimulationRunner, SimulationSpec
from simulation.scheduler import SchedulerHooks

__all__ = [
    "ActuatorTrace",
    "ClosedLoopAssemblyError",
    "ClosedLoopSimulationLog",
    "ControlTrace",
    "ObservationTrace",
    "PlantTrace",
    "V1ClosedLoopRunner",
]


Allocator = Callable[..., object]
ObservationFactory = Callable[[QuadState, float], object]
ActuatorContextFactory = Callable[[int, float], object]


class _ObservationAdapterProtocol(Protocol):
    def adapt(self, observation: Any) -> Any:
        """Adapt one explicit observation to the frozen controller input."""


class _ActuatorPolicyProtocol(Protocol):
    def decide(
        self,
        *,
        allocation_outcome: Any,
        previous_actuator_state: object | None,
        context: Any,
    ) -> Any:
        """Return an explicit actuator decision."""


class _ActuatorDecisionProtocol(Protocol):
    command: RotorCommand | None
    status: object
    reason: object


class ClosedLoopAssemblyError(RuntimeError):
    """An approved boundary could not provide the next required assembly input."""


@dataclass(frozen=True, slots=True)
class ObservationTrace:
    """Provenance recorded when one committed state is observed."""

    step_index: int
    timestamp: float
    source: str
    validity: bool


@dataclass(frozen=True, slots=True)
class ActuatorTrace:
    """One allocation outcome and the policy decision made from it."""

    step_index: int
    allocation_outcome: object
    decision: _ActuatorDecisionProtocol


@dataclass(frozen=True, slots=True)
class ControlTrace:
    """One controller update with its fixed reference and returned command record."""

    step_index: int
    timestamp: float
    reference: AttitudeReference
    control_step: ControlStep


@dataclass(frozen=True, slots=True)
class PlantTrace:
    """Actuator command and resulting rotor state at one physics boundary."""

    step_index: int
    timestamp: float
    command: RotorCommand
    plant_input: PlantInput


@dataclass(frozen=True, slots=True)
class ClosedLoopSimulationLog:
    """Formal simulation log plus closed-loop boundary provenance."""

    simulation: SimulationLog
    observations: tuple[ObservationTrace, ...]
    controls: tuple[ControlTrace, ...]
    actuators: tuple[ActuatorTrace, ...]
    plant_steps: tuple[PlantTrace, ...]
    random_seed: int


class V1ClosedLoopRunner:
    """Wire the minimal, attitude-only V1 benchmark closed loop once.

    The instance is single-use because the controller, actuator policy and plant all
    carry discrete state.  Reconstructing the assembly is the explicit reset boundary
    and prevents a second run from inheriting controller integrals, held commands or
    rotor state.
    """

    def __init__(
        self,
        *,
        runner: SimulationRunner,
        controller: ControllerPipeline,
        plant: SimulationPlant,
        params: QuadParams,
        attitude_reference: AttitudeReference,
        collective_thrust_N: float,
        observation_factory: ObservationFactory,
        observation_adapter: _ObservationAdapterProtocol,
        allocator: Allocator,
        actuator_policy: _ActuatorPolicyProtocol,
        actuator_context_factory: ActuatorContextFactory,
    ) -> None:
        thrust = float(collective_thrust_N)
        if not isfinite(thrust) or thrust < 0.0:
            raise ValueError("collective_thrust_N must be finite and non-negative")
        if not callable(allocator):
            raise TypeError("allocator must be callable")

        self._runner = runner
        self._controller = controller
        self._plant = plant
        self._params = params
        self._reference = attitude_reference
        self._collective_thrust_N = thrust
        if not callable(observation_factory):
            raise TypeError("observation_factory must be callable")
        if not callable(actuator_context_factory):
            raise TypeError("actuator_context_factory must be callable")
        self._observation_factory = observation_factory
        self._policy = actuator_policy
        self._adapter = observation_adapter
        self._allocator = allocator
        self._actuator_context_factory = actuator_context_factory
        self._has_run = False

    def run(
        self,
        *,
        spec: SimulationSpec,
        initial_state: QuadState,
        random_seed: int,
        quad_params_sha256: str | None = None,
        simulation_params_sha256: str | None = None,
        git_commit: str | None = None,
    ) -> ClosedLoopSimulationLog:
        """Run one explicit ``IDEAL_BENCHMARK`` closed-loop scenario.

        No random source is active in this benchmark path. ``random_seed`` is still
        required and recorded so the run has the same provenance shape as future noisy
        simulations and cannot silently omit its configured seed.
        """
        if self._has_run:
            raise ClosedLoopAssemblyError(
                "V1ClosedLoopRunner is single-use; reconstruct it to reset all state"
            )
        if type(random_seed) is not int:
            raise TypeError("random_seed must be an int")
        if not isinstance(initial_state, QuadState):
            raise TypeError("initial_state must be a QuadState")
        if abs(spec.dt_control_s - self._controller.dt_control_s) > (
            1e-12 * self._controller.dt_control_s
        ):
            raise ValueError(
                "SimulationSpec.dt_control_s must match the injected controller period"
            )
        self._has_run = True

        observations: list[ObservationTrace] = []
        controls: list[ControlTrace] = []
        actuators: list[ActuatorTrace] = []
        plant_steps: list[PlantTrace] = []
        feedback: AllocationFeedback | None = None

        def observe(step: SimulationStep, committed_state: np.ndarray) -> object:
            observation = self._observation_factory(
                QuadState.from_vector(committed_state),
                step.time_s,
            )
            source = getattr(observation, "source", None)
            source_value = getattr(source, "value", source)
            validity = getattr(observation, "validity", None)
            timestamp = getattr(observation, "timestamp", None)
            if source_value != "IDEAL_BENCHMARK":
                raise ClosedLoopAssemblyError(
                    "V1 observation factory must mark source as IDEAL_BENCHMARK"
                )
            if type(validity) is not bool or not validity:
                raise ClosedLoopAssemblyError(
                    "V1 observation factory must produce a valid observation"
                )
            if timestamp != step.time_s:
                raise ClosedLoopAssemblyError(
                    "observation timestamp must equal the current simulation time"
                )
            observations.append(
                ObservationTrace(
                    step_index=step.step_index,
                    timestamp=float(timestamp),
                    source=str(source_value),
                    validity=validity,
                )
            )
            return observation

        def control(step: SimulationStep, payload: object | None) -> RotorCommand:
            nonlocal feedback
            if payload is None:
                raise ClosedLoopAssemblyError(
                    "control boundary requires a current ControllerObservation"
                )
            adapted = self._adapter.adapt(payload)
            source = getattr(adapted, "source", None)
            source_value = getattr(source, "value", source)
            if (
                not adapted.validity
                or adapted.controller_state is None
                or source_value != "IDEAL_BENCHMARK"
            ):
                raise ClosedLoopAssemblyError(
                    "V1 benchmark control requires a valid IDEAL_BENCHMARK observation"
                )

            control_step: ControlStep = self._controller.step(
                state=adapted.controller_state,
                reference=self._reference,
                total_thrust_N=self._collective_thrust_N,
                dt_control_s=spec.dt_control_s,
                feedback=feedback,
            )
            controls.append(
                ControlTrace(
                    step_index=step.step_index,
                    timestamp=step.time_s,
                    reference=self._reference,
                    control_step=control_step,
                )
            )
            outcome = self._allocator(
                requested_wrench=control_step.wrench,
                params=self._params,
            )
            context = self._actuator_context_factory(
                step.step_index,
                step.time_s,
            )
            decision = cast(
                _ActuatorDecisionProtocol,
                self._policy.decide(
                    allocation_outcome=outcome,
                    previous_actuator_state=self._plant.rotor_state,
                    context=context,
                ),
            )
            feedback = AllocationFeedback.from_result(
                cast(Any, outcome),
                step_index=step.step_index,
            )
            actuators.append(
                ActuatorTrace(
                    step_index=step.step_index,
                    allocation_outcome=outcome,
                    decision=decision,
                )
            )
            command = getattr(decision, "command", None)
            if command is None:
                raise ClosedLoopAssemblyError(
                    "actuator policy produced no plant command for this simulation step"
                )
            if not isinstance(command, RotorCommand):
                raise ClosedLoopAssemblyError(
                    "actuator policy command must be a RotorCommand"
                )
            return command

        def advance_plant(
            step: SimulationStep,
            committed_state: np.ndarray,
            command: object | None,
        ) -> PlantInput:
            if not isinstance(command, RotorCommand):
                raise ClosedLoopAssemblyError(
                    "plant boundary requires the RotorCommand selected by actuator policy"
                )
            plant_input = self._plant.advance_input(step, committed_state, command)
            plant_steps.append(
                PlantTrace(
                    step_index=step.step_index,
                    timestamp=step.time_s,
                    command=command,
                    plant_input=plant_input,
                )
            )
            return plant_input

        hooks = SchedulerHooks(
            on_sensor=observe,
            on_control=control,
            on_plant_input=advance_plant,
            on_dynamics=self._plant.state_derivative,
        )
        simulation = self._runner.run(
            spec=spec,
            initial_state=initial_state.as_vector(),
            hooks=hooks,
            quad_params_sha256=quad_params_sha256,
            simulation_params_sha256=simulation_params_sha256,
            git_commit=git_commit,
            metadata=(
                ("observation_source", "IDEAL_BENCHMARK"),
                ("random_seed", str(random_seed)),
            ),
        )
        return ClosedLoopSimulationLog(
            simulation=simulation,
            observations=tuple(observations),
            controls=tuple(controls),
            actuators=tuple(actuators),
            plant_steps=tuple(plant_steps),
            random_seed=random_seed,
        )
