"""Short-scope ESTIMATED attitude observation assembly for the formal plant.

The experiment owns the cross-layer wiring. Simulation does not import estimation,
and the existing IDEAL_BENCHMARK runner remains a separate entry point. No result
files, performance metrics, noise, disturbances, or position control are produced.
"""

from __future__ import annotations

from dataclasses import dataclass, replace
from math import isfinite

from controllers import ControllerPipeline, ControlStep
from controllers.reference import AllocationFeedback, AttitudeReference
from core.contracts import (
    ActuatorDecisionContext,
    ConsumerObservationAdapter,
    ConsumerObservationProfile,
    ConsumerStateView,
    ControllerObservation,
    ObservationProviderStatus,
    ObservationSource,
    V1ActuatorPolicy,
)
from core.mixer import allocate
from core.params import QuadParams
from core.state import QuadState
from estimation.attitude import MinimalAttitudeEstimator
from estimation.provider_composition import EstimatedObservationProvider
from experiments.simulation.estimator_diagnostic_schema import EstimatorDiagnosticEventRecord
from experiments.simulation.formal_estimator_preflight import (
    InitialMeasurementProvenance,
    validate_first_control_initialization,
    validate_t0_measurement,
)
from simulation.clock import SimulationClock, SimulationStep
from simulation.motors import RotorCommand
from simulation.runner import (
    PlantAccelerationProvider,
    PlantInput,
    SensorContext,
    SimulationLog,
    SimulationPlant,
    SimulationRunner,
    SimulationSpec,
)
from simulation.scheduler import CommittedState, SchedulerHooks
from simulation.sensors import IdealImu

__all__ = [
    "ESTIMATED_ATTITUDE_LOOP",
    "EstimatedAttitudeLoopExperiment",
    "EstimatedAttitudeLoopResult",
    "EstimatedControlTrace",
    "EstimatedObservationGate",
    "EstimatedObservationRejected",
]

ESTIMATED_ATTITUDE_LOOP = "ESTIMATED_ATTITUDE_LOOP"


class EstimatedObservationRejected(RuntimeError):
    """A sensor or observation failed before a controller/plant update."""


@dataclass(frozen=True, slots=True)
class EstimatedBoundaryEvent:
    """Last entered experiment boundary, retained if a run fails."""

    stage: str
    step_index: int
    timestamp: float
    sample_index: int | None
    observed_source: ObservationSource | None


class EstimatedObservationGate:
    """Fail-fast consumer boundary for one explicitly ESTIMATED attitude loop.

    The field-level adapter determines consumer validity. Aggregate
    ``ControllerObservation.validity`` may remain false for an attitude-only estimate.
    """

    def __init__(self, *, sensor_every_steps: int) -> None:
        if type(sensor_every_steps) is not int or sensor_every_steps < 1:
            raise ValueError("sensor_every_steps must be a positive integer")
        self._sensor_every_steps = sensor_every_steps

    def accept(
        self, *, observation: object, control_step: SimulationStep
    ) -> ConsumerStateView:
        if not isinstance(observation, ControllerObservation):
            raise EstimatedObservationRejected("control requires a ControllerObservation")
        if observation.source is not ObservationSource.ESTIMATED:
            raise EstimatedObservationRejected("observation source must be ESTIMATED")
        sample_index = observation.sample_index
        if sample_index is None or sample_index > control_step.step_index:
            raise EstimatedObservationRejected("sample index is missing or in the future")
        if sample_index % self._sensor_every_steps != 0:
            raise EstimatedObservationRejected("sample index is not a sensor event")
        expected_time = sample_index * control_step.dt_physics_s
        if observation.timestamp != expected_time or observation.timestamp > control_step.time_s:
            raise EstimatedObservationRejected("observation timestamp does not match sample index")
        if control_step.step_index - sample_index >= self._sensor_every_steps:
            raise EstimatedObservationRejected("observation is stale")

        adapted = ConsumerObservationAdapter.adapt(
            observation, ConsumerObservationProfile.ATTITUDE_INNER_LOOP
        )
        if not adapted.accepted or adapted.state_view is None:
            raise EstimatedObservationRejected(
                adapted.rejection_reason or "required observation fields are invalid"
            )
        return adapted.state_view


@dataclass(frozen=True, slots=True)
class EstimatedControlTrace:
    """Audit-only record of an existing control, allocation and actuator decision."""

    step_index: int
    timestamp: float
    controller_output: ControlStep
    mixer_output: object
    actuator_command: RotorCommand


@dataclass(frozen=True, slots=True)
class EstimatedAttitudeLoopResult:
    """Boundary records only; no flight-performance conclusion is computed."""

    simulation: SimulationLog
    contexts: tuple[SensorContext, ...]
    observations: tuple[ControllerObservation, ...]
    accepted_views: tuple[ConsumerStateView, ...]
    controls: tuple[ControlStep, ...]
    control_traces: tuple[EstimatedControlTrace, ...]
    diagnostic_events: tuple[EstimatorDiagnosticEventRecord, ...] = ()
    mode: str = ESTIMATED_ATTITUDE_LOOP


class EstimatedAttitudeLoopExperiment:
    """Single-use formal-plant assembly with one estimated observation source."""

    def __init__(
        self,
        *,
        runner: SimulationRunner,
        plant: SimulationPlant,
        controller: ControllerPipeline,
        params: QuadParams,
        attitude_reference: AttitudeReference,
        collective_thrust_N: float,
        sensor: IdealImu,
        estimator: MinimalAttitudeEstimator,
        random_seed: int,
    ) -> None:
        if type(sensor) is not IdealImu or sensor.noise_enabled:
            raise ValueError("first-stage estimated loop requires a noiseless IdealImu")
        if type(estimator) is not MinimalAttitudeEstimator:
            raise TypeError("first-stage estimated loop requires MinimalAttitudeEstimator")
        if estimator.status is not ObservationProviderStatus.UNINITIALIZED:
            raise ValueError("estimated loop requires a fresh estimator")
        if not isinstance(controller, ControllerPipeline):
            raise TypeError("controller must be the existing ControllerPipeline")
        if controller.step_count != 0:
            raise ValueError("estimated loop requires a fresh controller")
        if type(random_seed) is not int:
            raise TypeError("random_seed must be an int")
        thrust = float(collective_thrust_N)
        if not isfinite(thrust) or thrust < 0.0:
            raise ValueError("collective_thrust_N must be finite and non-negative")

        self._runner = runner
        self._plant = plant
        self._acceleration = PlantAccelerationProvider(plant=plant)
        self._controller = controller
        self._params = params
        self._reference = attitude_reference
        self._thrust_N = thrust
        self._sensor = sensor
        self._provider = EstimatedObservationProvider(estimator)
        self._estimator = estimator
        self._seed = random_seed
        self._policy = V1ActuatorPolicy(
            command_factory=lambda values: RotorCommand(rotor_speed_squared_radps2=values)
        )
        self._has_run = False
        self._last_event: EstimatedBoundaryEvent | None = None
        self._formal_preflight_armed = False
        self._initialization_provenance: InitialMeasurementProvenance | None = None

    @property
    def last_event(self) -> EstimatedBoundaryEvent | None:
        """Return the most recent sensor/control boundary for failure auditing."""
        return self._last_event

    @property
    def initialization_provenance(self) -> InitialMeasurementProvenance | None:
        return self._initialization_provenance

    @property
    def formal_preflight_armed(self) -> bool:
        return self._formal_preflight_armed

    def arm_formal_preflight(self) -> None:
        """Require a fresh estimator now and a verified t0 sample before first control."""
        if (
            self._has_run
            or self._provider.status is not ObservationProviderStatus.UNINITIALIZED
            or self._controller.step_count != 0
            or self._initialization_provenance is not None
        ):
            raise ValueError("formal estimated arm requires a fresh UNINITIALIZED estimator")
        self._formal_preflight_armed = True

    def run(
        self,
        *,
        spec: SimulationSpec,
        initial_state: QuadState,
        quad_params_sha256: str | None = None,
        simulation_params_sha256: str | None = None,
        git_commit: str | None = None,
    ) -> EstimatedAttitudeLoopResult:
        """Wire the source into a formal run; abort on any estimated-path failure."""
        if self._has_run:
            raise RuntimeError("estimated attitude experiment is single-use")
        if not isinstance(initial_state, QuadState):
            raise TypeError("initial_state must be a QuadState")
        if abs(spec.dt_control_s - self._controller.dt_control_s) > (
            1e-12 * self._controller.dt_control_s
        ):
            raise ValueError("control period does not match the controller")

        timing = SimulationClock(
            dt_physics_s=spec.dt_physics_s,
            dt_control_s=spec.dt_control_s,
            dt_sensor_s=spec.dt_sensor_s,
            duration_s=spec.duration_s,
        )
        gate = EstimatedObservationGate(sensor_every_steps=timing.sensor_every_steps)
        initial_input = self._plant.initial_input()
        self._has_run = True

        contexts: list[SensorContext] = []
        observations: list[ControllerObservation] = []
        accepted_views: list[ConsumerStateView] = []
        controls: list[ControlStep] = []
        control_traces: list[EstimatedControlTrace] = []
        diagnostic_events: list[EstimatorDiagnosticEventRecord] = []
        feedback: AllocationFeedback | None = None

        def observe(
            step: SimulationStep, committed: CommittedState, previous: object
        ) -> ControllerObservation:
            self._last_event = EstimatedBoundaryEvent(
                "sensor", step.step_index, step.time_s, step.step_index,
                ObservationSource.ESTIMATED,
            )
            if not isinstance(previous, PlantInput):
                raise EstimatedObservationRejected("sensor requires a prior PlantInput")
            context = self._acceleration.context(
                step=step, committed_state=committed, held_input=previous
            )
            measurement = self._sensor.sample(
                state=context.state,
                time_s=context.time_s,
                acceleration_world_mps2=context.acceleration_world_mps2,
            )
            provenance: InitialMeasurementProvenance | None = None
            if (
                self._formal_preflight_armed
                and self._provider.status is ObservationProviderStatus.UNINITIALIZED
            ):
                try:
                    provenance = validate_t0_measurement(context=context, measurement=measurement)
                except (TypeError, ValueError) as error:
                    raise EstimatedObservationRejected(str(error)) from error
            if measurement.time_s != context.time_s:
                raise EstimatedObservationRejected("IMU timestamp does not match context")
            if self._provider.status is ObservationProviderStatus.UNINITIALIZED:
                observation = self._provider.initialize(measurement)
                if provenance is not None:
                    self._initialization_provenance = provenance
            else:
                observation = self._provider.update(measurement)
            if observation.timestamp != measurement.time_s:
                raise EstimatedObservationRejected("observation timestamp does not match IMU")
            sampled = replace(observation, sample_index=context.physics_step_index)
            diagnostic = self._estimator.diagnostic_snapshot
            if diagnostic is not None:
                diagnostic_events.append(
                    EstimatorDiagnosticEventRecord.from_context(
                        snapshot=replace(diagnostic, sample_index=context.physics_step_index),
                        context=context,
                    )
                )
            contexts.append(context)
            observations.append(sampled)
            return sampled

        def control(step: SimulationStep, payload: object | None) -> RotorCommand:
            nonlocal feedback
            self._last_event = EstimatedBoundaryEvent(
                "control", step.step_index, step.time_s,
                payload.sample_index if isinstance(payload, ControllerObservation) else None,
                payload.source if isinstance(payload, ControllerObservation) else None,
            )
            if self._formal_preflight_armed and self._controller.step_count == 0:
                try:
                    validate_first_control_initialization(
                        estimator_status=self._provider.status,
                        provenance=self._initialization_provenance,
                        observation=payload,
                        control_step=step,
                    )
                except ValueError as error:
                    raise EstimatedObservationRejected(str(error)) from error
            view = gate.accept(observation=payload, control_step=step)
            control_result = self._controller.step(
                state=view.state,
                reference=self._reference,
                total_thrust_N=self._thrust_N,
                dt_control_s=spec.dt_control_s,
                feedback=feedback,
            )
            allocation = allocate(requested_wrench=control_result.wrench, params=self._params)
            decision = self._policy.decide(
                allocation_outcome=allocation,
                previous_actuator_state=self._plant.rotor_state,
                context=ActuatorDecisionContext(
                    step_index=step.step_index, time_s=step.time_s
                ),
            )
            if not isinstance(decision.command, RotorCommand):
                raise EstimatedObservationRejected(
                    "actuator policy did not produce a RotorCommand"
                )
            feedback = AllocationFeedback.from_result(allocation, step_index=step.step_index)
            accepted_views.append(view)
            controls.append(control_result)
            control_traces.append(
                EstimatedControlTrace(
                    step_index=step.step_index,
                    timestamp=step.time_s,
                    controller_output=control_result,
                    mixer_output=allocation,
                    actuator_command=decision.command,
                )
            )
            return decision.command

        hooks = SchedulerHooks(
            on_sensor_context=observe,
            on_control=control,
            on_plant_input=self._plant.advance_input,
            on_dynamics=self._plant.state_derivative,
        )
        simulation = self._runner.run(
            spec=spec,
            initial_state=initial_state.as_vector(),
            initial_plant_input=initial_input,
            hooks=hooks,
            quad_params_sha256=quad_params_sha256,
            simulation_params_sha256=simulation_params_sha256,
            git_commit=git_commit,
            metadata=(
                ("run_mode", ESTIMATED_ATTITUDE_LOOP),
                ("observation_source", ObservationSource.ESTIMATED.value),
                ("random_seed", str(self._seed)),
            ),
        )
        return EstimatedAttitudeLoopResult(
            simulation=simulation,
            contexts=tuple(contexts),
            observations=tuple(observations),
            accepted_views=tuple(accepted_views),
            controls=tuple(controls),
            control_traces=tuple(control_traces),
            diagnostic_events=tuple(diagnostic_events),
        )
