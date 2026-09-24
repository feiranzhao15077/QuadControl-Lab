"""Symmetric in-memory audit records for future paired runs; no file output."""

from __future__ import annotations

from dataclasses import dataclass
from math import isfinite

from controllers.pipeline import ControlStep
from core.contracts import FieldValidity, ObservationSource
from core.state import QuadState
from experiments.simulation.environment_fingerprint import EnvironmentFingerprint
from experiments.simulation.estimated_attitude_loop import EstimatedAttitudeLoopResult
from experiments.simulation.paired_protocol import PairedLogSchema
from experiments.simulation.paired_run_descriptor import PairRunDescriptor
from simulation.motors import RotorCommand
from simulation.runner import ClosedLoopSimulationLog, SimulationLog

__all__ = [
    "PairedAudit",
    "PairedControlRow",
    "PairedFailureEvent",
    "PairedLog",
    "PairedMeta",
    "PairedObservationAuditError",
    "PairedObservationRow",
    "PairedTruthRow",
    "adapt_estimated_log",
    "adapt_ideal_log",
    "require_complete_record",
]


class PairedObservationAuditError(ValueError):
    """An observation violated the paired source or validity contract."""

    def __init__(
        self,
        message: str,
        *,
        invalid_observation_count: int = 1,
        source_transition: bool = False,
        failure_event: PairedFailureEvent | None = None,
    ) -> None:
        super().__init__(message)
        self.invalid_observation_count = invalid_observation_count
        self.source_transition = source_transition
        self.failure_event = failure_event


def require_complete_record(
    record: object,
    required_fields: tuple[str, ...],
    *,
    nullable_fields: frozenset[str] = frozenset(),
) -> None:
    """Reject missing or null schema fields before accepting a paired record."""
    if any(not hasattr(record, name) for name in required_fields):
        raise ValueError("paired log record is missing required fields")
    if any(
        getattr(record, name) is None
        for name in required_fields
        if name not in nullable_fields
    ):
        raise ValueError("paired log record contains null required fields")


@dataclass(frozen=True, slots=True)
class PairedMeta:
    experiment_id: str
    source: ObservationSource
    config_hash: str
    code_revision: str
    code_tree_sha256: str
    worktree_dirty: bool
    environment_fingerprint: EnvironmentFingerprint
    plant_hash: str
    controller_hash: str
    actuator_hash: str

    @property
    def git_revision(self) -> str:
        return self.code_revision

    @property
    def dirty_state(self) -> bool:
        return self.worktree_dirty

    @property
    def configuration_hash(self) -> str:
        return self.config_hash


@dataclass(frozen=True, slots=True)
class PairedObservationRow:
    source: ObservationSource
    timestamp: float
    sample_index: int
    attitude: tuple[float, float, float, float]
    angular_velocity: tuple[float, float, float]
    observation_age: float
    validity: bool
    step: int


@dataclass(frozen=True, slots=True)
class PairedControlRow:
    control_step_index: int
    timestamp: float
    controller_output: ControlStep
    mixer_output: object
    actuator_command: RotorCommand


@dataclass(frozen=True, slots=True)
class PairedTruthRow:
    state_index: int
    timestamp: float
    true_attitude: tuple[float, float, float, float]
    true_angular_velocity: tuple[float, float, float]

    @property
    def attitude_truth(self) -> tuple[float, float, float, float]:
        return self.true_attitude

    @property
    def angular_velocity_truth(self) -> tuple[float, float, float]:
        return self.true_angular_velocity


@dataclass(frozen=True, slots=True)
class PairedFailureEvent:
    arm: ObservationSource
    stage: str
    step_index: int | None
    timestamp: float | None
    sample_index: int | None
    observed_source: ObservationSource | None


@dataclass(frozen=True, slots=True)
class PairedAudit:
    invalid_observation_count: int = 0
    rejected_observation_count: int = 0
    fallback_count: int = 0
    source_transition: tuple[bool, ...] = ()
    failure_reason: str | None = None
    failure_event: PairedFailureEvent | None = None

    @property
    def rejection_count(self) -> int:
        return self.rejected_observation_count

    @property
    def failure_step(self) -> int | None:
        return self.failure_event.step_index if self.failure_event is not None else None


@dataclass(frozen=True, slots=True)
class PairedLog:
    meta: PairedMeta
    observations: tuple[PairedObservationRow, ...]
    controls: tuple[PairedControlRow, ...]
    truth: tuple[PairedTruthRow, ...]
    audit: PairedAudit

    def __post_init__(self) -> None:
        schema = PairedLogSchema()
        require_complete_record(self.meta, schema.meta)
        require_complete_record(
            self.audit, schema.audit,
            nullable_fields=frozenset(("failure_step", "failure_reason")),
        )
        for observation_row in self.observations:
            require_complete_record(observation_row, schema.observation)
            if observation_row.source is not self.meta.source or not observation_row.validity:
                raise PairedObservationAuditError(
                    "invalid or changed observation source reached paired logging",
                    source_transition=observation_row.source is not self.meta.source,
                    failure_event=PairedFailureEvent(
                        self.meta.source, "log_validation", observation_row.step,
                        observation_row.timestamp, observation_row.sample_index,
                        observation_row.source,
                    ),
                )
            if (
                observation_row.sample_index > observation_row.step
                or observation_row.sample_index < 0
            ):
                raise ValueError("observation sample index is outside the control boundary")
            if (
                not isfinite(observation_row.observation_age)
                or observation_row.observation_age < 0.0
            ):
                raise ValueError("observation age must be finite and non-negative")
        for control_row in self.controls:
            require_complete_record(control_row, schema.control)
        for truth_row in self.truth:
            require_complete_record(truth_row, schema.plant_truth)
        if len(self.observations) != len(self.controls):
            raise ValueError("paired log must record every controller consumption")
        if len(self.audit.source_transition) != len(self.observations):
            raise ValueError("source transition audit must cover every consumption")
        if (
            self.audit.fallback_count != 0
            or self.audit.rejected_observation_count != 0
            or self.audit.invalid_observation_count != 0
            or any(self.audit.source_transition)
        ):
            raise ValueError("failed observation audit cannot be accepted as a paired log")
        if not self.observations or not self.controls or not self.truth:
            raise ValueError("paired log is missing required event records")


def _meta(descriptor: PairRunDescriptor) -> PairedMeta:
    return PairedMeta(
        experiment_id=descriptor.experiment_id,
        source=descriptor.observation_source,
        config_hash=descriptor.configuration_hash,
        code_revision=descriptor.code_revision,
        code_tree_sha256=descriptor.code_tree_sha256,
        worktree_dirty=descriptor.worktree_dirty,
        environment_fingerprint=descriptor.environment_fingerprint,
        plant_hash=descriptor.plant_hash,
        controller_hash=descriptor.controller_hash,
        actuator_hash=descriptor.actuator_hash,
    )


def _require_provenance(simulation: SimulationLog, descriptor: PairRunDescriptor) -> None:
    if (
        simulation.quad_params_sha256 != descriptor.quad_params_sha256
        or simulation.simulation_params_sha256 != descriptor.simulation_params_sha256
        or simulation.git_commit != descriptor.code_revision
    ):
        raise ValueError("paired simulation provenance is missing or mismatched")


def _truth_at(*, step_index: int, initial_state: QuadState, simulation: SimulationLog) -> QuadState:
    if step_index == 0:
        return initial_state
    if step_index < 0 or step_index > simulation.steps:
        raise ValueError("truth step is outside the simulation log")
    return QuadState.from_vector(simulation.outcomes[step_index - 1].state)


def _truth_rows(simulation: SimulationLog) -> tuple[PairedTruthRow, ...]:
    rows: list[PairedTruthRow] = []
    for outcome in simulation.outcomes:
        state = QuadState.from_vector(outcome.state)
        state_index = outcome.step.step_index + 1
        rows.append(
            PairedTruthRow(
                state_index=state_index,
                timestamp=state_index * outcome.step.dt_physics_s,
                true_attitude=tuple(state.attitude_wb),
                true_angular_velocity=tuple(state.angular_velocity_body_radps),
            )
        )
    return tuple(rows)


def adapt_ideal_log(
    result: ClosedLoopSimulationLog,
    *,
    descriptor: PairRunDescriptor,
    initial_state: QuadState,
) -> PairedLog:
    """Recover IDEAL sensor values from the committed state at each sensor trace."""
    if descriptor.observation_source is not ObservationSource.IDEAL_BENCHMARK:
        raise ValueError("IDEAL log requires an IDEAL descriptor")
    _require_provenance(result.simulation, descriptor)
    if result.random_seed != descriptor.seed:
        raise ValueError("IDEAL seed differs from the paired descriptor")
    observations: list[PairedObservationRow] = []
    controls: list[PairedControlRow] = []
    if len(result.controls) != sum(outcome.controlled for outcome in result.simulation.outcomes):
        raise ValueError("IDEAL control trace omits a control event")
    for sample in result.observations:
        if sample.source != ObservationSource.IDEAL_BENCHMARK.value or not sample.validity:
            raise PairedObservationAuditError(
                "IDEAL sensor trace has wrong source or invalid fields",
                source_transition=sample.source != ObservationSource.IDEAL_BENCHMARK.value,
                failure_event=PairedFailureEvent(
                    ObservationSource.IDEAL_BENCHMARK, "log_validation",
                    sample.step_index, sample.timestamp, sample.step_index,
                    (
                        ObservationSource(sample.source)
                        if sample.source in ObservationSource._value2member_map_
                        else None
                    ),
                ),
            )
    for control, actuator in zip(result.controls, result.actuators, strict=True):
        samples = [item for item in result.observations if item.step_index <= control.step_index]
        if not samples:
            raise ValueError("control has no preceding IDEAL observation")
        sample = samples[-1]
        if sample.timestamp != sample.step_index * descriptor.dt_physics_s:
            raise PairedObservationAuditError(
                "IDEAL sample timestamp is off the physics grid",
                failure_event=PairedFailureEvent(
                    ObservationSource.IDEAL_BENCHMARK, "log_validation",
                    control.step_index, control.timestamp, sample.step_index,
                    ObservationSource.IDEAL_BENCHMARK,
                ),
            )
        state = _truth_at(
            step_index=sample.step_index,
            initial_state=initial_state,
            simulation=result.simulation,
        )
        observations.append(
            PairedObservationRow(
                source=ObservationSource.IDEAL_BENCHMARK,
                timestamp=sample.timestamp,
                sample_index=sample.step_index,
                attitude=tuple(state.attitude_wb),
                angular_velocity=tuple(state.angular_velocity_body_radps),
                observation_age=control.timestamp - sample.timestamp,
                validity=True,
                step=control.step_index,
            )
        )
        if actuator.step_index != control.step_index or not isinstance(
            actuator.decision.command, RotorCommand
        ):
            raise ValueError("IDEAL actuator trace does not match control event")
        controls.append(
            PairedControlRow(
                control_step_index=control.step_index,
                timestamp=control.timestamp,
                controller_output=control.control_step,
                mixer_output=actuator.allocation_outcome,
                actuator_command=actuator.decision.command,
            )
        )
    return PairedLog(
        meta=_meta(descriptor),
        observations=tuple(observations),
        controls=tuple(controls),
        truth=_truth_rows(result.simulation),
        audit=PairedAudit(source_transition=_source_transitions(observations)),
    )


def adapt_estimated_log(
    result: EstimatedAttitudeLoopResult,
    *,
    descriptor: PairRunDescriptor,
) -> PairedLog:
    """Record the accepted partial observation and existing actuation traces."""
    if descriptor.observation_source is not ObservationSource.ESTIMATED:
        raise ValueError("ESTIMATED log requires an ESTIMATED descriptor")
    _require_provenance(result.simulation, descriptor)
    observations: list[PairedObservationRow] = []
    controls: list[PairedControlRow] = []
    if len(result.control_traces) != sum(
        outcome.controlled for outcome in result.simulation.outcomes
    ):
        raise ValueError("ESTIMATED control trace omits a control event")
    for sample in result.observations:
        if (
            sample.source is not ObservationSource.ESTIMATED
            or sample.sample_index is None
            or sample.timestamp != sample.sample_index * descriptor.dt_physics_s
            or sample.field_validity is None
            or sample.field_validity.attitude is not FieldValidity.VALID
            or sample.field_validity.angular_velocity is not FieldValidity.VALID
        ):
            raise PairedObservationAuditError(
                "ESTIMATED sensor trace has wrong source, time or required fields",
                source_transition=sample.source is not ObservationSource.ESTIMATED,
                failure_event=PairedFailureEvent(
                    ObservationSource.ESTIMATED, "log_validation",
                    sample.sample_index, sample.timestamp, sample.sample_index,
                    sample.source,
                ),
            )
    for view, trace in zip(result.accepted_views, result.control_traces, strict=True):
        samples = [
            item for item in result.observations
            if item.sample_index is not None and item.sample_index <= trace.step_index
        ]
        if not samples:
            raise ValueError("control has no preceding ESTIMATED observation")
        sample = samples[-1]
        if (
            sample.source is not ObservationSource.ESTIMATED
            or view.source is not ObservationSource.ESTIMATED
            or view.timestamp != sample.timestamp
            or sample.sample_index is None
            or sample.timestamp != sample.sample_index * descriptor.dt_physics_s
            or view.field_validity.attitude is not FieldValidity.VALID
            or view.field_validity.angular_velocity is not FieldValidity.VALID
        ):
            raise PairedObservationAuditError(
                "ESTIMATED source, timestamp or required fields are invalid",
                source_transition=sample.source is not ObservationSource.ESTIMATED,
                failure_event=PairedFailureEvent(
                    ObservationSource.ESTIMATED, "log_validation",
                    trace.step_index, trace.timestamp, sample.sample_index,
                    sample.source,
                ),
            )
        observations.append(
            PairedObservationRow(
                source=ObservationSource.ESTIMATED,
                timestamp=sample.timestamp,
                sample_index=sample.sample_index,
                attitude=tuple(view.state.attitude_wb),
                angular_velocity=tuple(view.state.angular_velocity_body_radps),
                observation_age=trace.timestamp - sample.timestamp,
                validity=True,
                step=trace.step_index,
            )
        )
        controls.append(
            PairedControlRow(
                control_step_index=trace.step_index,
                timestamp=trace.timestamp,
                controller_output=trace.controller_output,
                mixer_output=trace.mixer_output,
                actuator_command=trace.actuator_command,
            )
        )
    return PairedLog(
        meta=_meta(descriptor),
        observations=tuple(observations),
        controls=tuple(controls),
        truth=_truth_rows(result.simulation),
        audit=PairedAudit(source_transition=_source_transitions(observations)),
    )


def _source_transitions(rows: list[PairedObservationRow]) -> tuple[bool, ...]:
    previous: ObservationSource | None = None
    transitions: list[bool] = []
    for row in rows:
        transitions.append(previous is not None and row.source is not previous)
        previous = row.source
    return tuple(transitions)
