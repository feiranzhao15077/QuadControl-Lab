"""Descriptor, schema and locked-call checks without executing either simulation."""

from __future__ import annotations

import subprocess
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace
from typing import cast

import numpy as np
import pytest

from controllers.pipeline import ControlStep
from core.contracts import (
    ConsumerObservationAdapter,
    ConsumerObservationProfile,
    ControllerObservation,
    FieldValidity,
    ObservationSource,
    ObservationValidity,
)
from core.params import QuadParams, SimulationParams
from core.state import stationary_state
from experiments.simulation import paired_run_descriptor as descriptor_module
from experiments.simulation import paired_runner as paired_runner_module
from experiments.simulation.baseline import BaselineScenario
from experiments.simulation.environment_fingerprint import capture_environment_fingerprint
from experiments.simulation.estimated_attitude_loop import (
    EstimatedAttitudeLoopExperiment,
    EstimatedAttitudeLoopResult,
    EstimatedControlTrace,
)
from experiments.simulation.paired_configuration import (
    PairedExperimentConfig,
    assert_pair_parity,
    build_paired_experiments,
)
from experiments.simulation.paired_logging import (
    PairedAudit,
    PairedControlRow,
    PairedLog,
    PairedMeta,
    PairedObservationAuditError,
    PairedObservationRow,
    PairedTruthRow,
    adapt_estimated_log,
    adapt_ideal_log,
    require_complete_record,
)
from experiments.simulation.paired_protocol import PairedLogSchema
from experiments.simulation.paired_run_descriptor import (
    assert_descriptor_pair,
    build_pair_descriptors,
)
from experiments.simulation.paired_runner import PairedRunFailure, PairedRunner
from simulation.clock import SimulationStep
from simulation.motors import RotorCommand
from simulation.runner import (
    ActuatorTrace,
    ClosedLoopSimulationLog,
    ControlTrace,
    ObservationTrace,
    SimulationLog,
    V1ClosedLoopRunner,
)
from simulation.scheduler import StepOutcome

pytestmark = pytest.mark.unit
REVISION = subprocess.run(
    ["git", "rev-parse", "HEAD"],
    cwd=Path(__file__).resolve().parents[2],
    check=True, capture_output=True, text=True,
).stdout.strip()
FINGERPRINT = capture_environment_fingerprint()


def _prepared(params: QuadParams, simulation_params: SimulationParams):
    config = PairedExperimentConfig(
        params=params,
        simulation_params=simulation_params,
        scenario=BaselineScenario.HOVER,
    )
    ideal, estimated = build_paired_experiments(config)
    descriptors = build_pair_descriptors(ideal, estimated, code_revision=REVISION)
    return ideal, estimated, *descriptors


def test_descriptors_share_all_fixed_hashes_and_revision(
    params: QuadParams, simulation_params: SimulationParams
) -> None:
    ideal, estimated, ideal_descriptor, estimated_descriptor = _prepared(
        params, simulation_params
    )
    assert_pair_parity(ideal, estimated)
    assert_descriptor_pair(ideal, estimated, ideal_descriptor, estimated_descriptor)
    for field_name in (
        "experiment_id", "configuration_hash", "plant_hash", "controller_hash",
        "actuator_hash", "initial_state_hash", "reference_hash", "seed",
        "dt_physics_s", "dt_control_s", "dt_sensor_s", "horizon_s",
        "quad_params_sha256", "simulation_params_sha256", "code_revision",
        "code_tree_sha256", "worktree_dirty",
        "environment_fingerprint",
    ):
        assert getattr(ideal_descriptor, field_name) == getattr(estimated_descriptor, field_name)
    assert ideal_descriptor.observation_source is ObservationSource.IDEAL_BENCHMARK
    assert estimated_descriptor.observation_source is ObservationSource.ESTIMATED
    assert ideal_descriptor.code_revision == REVISION
    assert len(ideal_descriptor.code_tree_sha256) == 64
    assert isinstance(ideal_descriptor.worktree_dirty, bool)
    assert ideal_descriptor.seed == simulation_params.random_seed
    assert len(ideal_descriptor.configuration_hash) == 64


def test_claimed_revision_must_match_head(
    params: QuadParams, simulation_params: SimulationParams
) -> None:
    config = PairedExperimentConfig(params, simulation_params, BaselineScenario.HOVER)
    ideal, estimated = build_paired_experiments(config)
    with pytest.raises(ValueError, match="current Git HEAD"):
        build_pair_descriptors(ideal, estimated, code_revision="0" * 40)


def test_source_tree_change_is_rejected_before_execution(
    params: QuadParams,
    simulation_params: SimulationParams,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    ideal, estimated, ideal_descriptor, estimated_descriptor = _prepared(
        params, simulation_params
    )
    boundary = PairedRunner(
        ideal=ideal, estimated=estimated,
        ideal_descriptor=ideal_descriptor, estimated_descriptor=estimated_descriptor,
    )
    monkeypatch.setattr(
        descriptor_module, "_code_provenance",
        lambda: (REVISION, "0" * 64, ideal_descriptor.worktree_dirty),
    )
    with pytest.raises(ValueError, match="paired descriptors differ"):
        boundary.preflight()
    assert ideal.controller.step_count == estimated.controller.step_count == 0


@pytest.mark.parametrize(
    "changed_field",
    [
        "configuration_hash", "plant_hash", "controller_hash", "actuator_hash",
        "initial_state_hash", "reference_hash", "seed", "dt_physics_s", "horizon_s",
        "code_revision", "observation_source",
    ],
)
def test_changed_fixed_descriptor_or_source_is_rejected(
    params: QuadParams, simulation_params: SimulationParams, changed_field: str
) -> None:
    ideal, estimated, ideal_descriptor, estimated_descriptor = _prepared(
        params, simulation_params
    )
    if changed_field == "seed":
        replacement = estimated_descriptor.seed + 1
    elif changed_field in {"dt_physics_s", "horizon_s"}:
        replacement = getattr(estimated_descriptor, changed_field) * 2.0
    elif changed_field == "code_revision":
        replacement = "1234567"
    elif changed_field == "observation_source":
        replacement = ObservationSource.IDEAL_BENCHMARK
    else:
        replacement = "0" * 64
    changed = replace(estimated_descriptor, **{changed_field: replacement})
    with pytest.raises(ValueError):
        assert_descriptor_pair(ideal, estimated, ideal_descriptor, changed)


def test_runner_uses_locked_inputs_and_fails_without_fallback(
    params: QuadParams,
    simulation_params: SimulationParams,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    ideal, estimated, ideal_descriptor, estimated_descriptor = _prepared(
        params, simulation_params
    )
    assert isinstance(ideal.runner, V1ClosedLoopRunner)
    assert isinstance(estimated.runner, EstimatedAttitudeLoopExperiment)
    boundary = PairedRunner(
        ideal=ideal,
        estimated=estimated,
        ideal_descriptor=ideal_descriptor,
        estimated_descriptor=estimated_descriptor,
    )
    boundary.preflight()
    calls: list[dict[str, object]] = []

    def reject_before_simulation(**kwargs):
        calls.append(kwargs)
        raise RuntimeError("unit sentinel; simulation was not called")

    monkeypatch.setattr(ideal.runner, "run", reject_before_simulation)
    with pytest.raises(PairedRunFailure) as error:
        boundary.run()
    assert len(calls) == 1
    assert calls[0]["spec"] is ideal.spec
    assert calls[0]["initial_state"] is ideal.initial_state
    assert calls[0]["random_seed"] == ideal_descriptor.seed
    assert calls[0]["quad_params_sha256"] == ideal_descriptor.quad_params_sha256
    assert calls[0]["simulation_params_sha256"] == ideal_descriptor.simulation_params_sha256
    assert calls[0]["git_commit"] == REVISION
    assert error.value.audit.fallback_count == 0
    assert error.value.audit.failure_event is not None
    assert error.value.audit.failure_event.arm is ObservationSource.IDEAL_BENCHMARK
    assert error.value.audit.failure_event.stage == "ideal_run"
    assert estimated.controller.step_count == 0


def test_estimated_call_receives_same_locked_provenance_without_simulation(
    params: QuadParams,
    simulation_params: SimulationParams,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    ideal, estimated, ideal_descriptor, estimated_descriptor = _prepared(
        params, simulation_params
    )
    assert isinstance(ideal.runner, V1ClosedLoopRunner)
    assert isinstance(estimated.runner, EstimatedAttitudeLoopExperiment)
    boundary = PairedRunner(
        ideal=ideal,
        estimated=estimated,
        ideal_descriptor=ideal_descriptor,
        estimated_descriptor=estimated_descriptor,
    )
    captured: list[dict[str, object]] = []
    monkeypatch.setattr(ideal.runner, "run", lambda **kwargs: object())
    monkeypatch.setattr(paired_runner_module, "adapt_ideal_log", lambda *args, **kwargs: object())

    def reject_before_simulation(**kwargs):
        captured.append(kwargs)
        raise RuntimeError("unit sentinel; simulation was not called")

    monkeypatch.setattr(estimated.runner, "run", reject_before_simulation)
    with pytest.raises(PairedRunFailure):
        boundary.run()
    assert len(captured) == 1
    assert captured[0]["spec"] is estimated.spec is ideal.spec
    assert captured[0]["initial_state"] is estimated.initial_state is ideal.initial_state
    assert captured[0]["quad_params_sha256"] == ideal_descriptor.quad_params_sha256
    assert captured[0]["simulation_params_sha256"] == ideal_descriptor.simulation_params_sha256
    assert captured[0]["git_commit"] == REVISION


def test_symmetric_schema_and_missing_fields_or_fallback_are_rejected() -> None:
    schema = PairedLogSchema()
    for record_type, required in (
        (PairedObservationRow, schema.observation),
        (PairedControlRow, schema.control),
        (PairedTruthRow, schema.plant_truth),
        (PairedAudit, schema.audit),
    ):
        assert all(hasattr(record_type, name) for name in required)
    for name in schema.meta:
        assert hasattr(PairedMeta, name)
    with pytest.raises(ValueError, match="missing required fields"):
        require_complete_record(
            SimpleNamespace(source=ObservationSource.ESTIMATED), schema.observation
        )
    with pytest.raises(ValueError, match="failed observation audit"):
        PairedLog(
            meta=PairedMeta(
                "pair", ObservationSource.ESTIMATED, "hash", REVISION,
                "tree", True, FINGERPRINT, "p", "c", "a",
            ),
            observations=(),
            controls=(),
            truth=(),
            audit=PairedAudit(fallback_count=1),
        )


@pytest.mark.parametrize(
    ("source", "validity"),
    [
        (ObservationSource.IDEAL_BENCHMARK, True),
        (ObservationSource.ESTIMATED, False),
    ],
)
def test_invalid_or_switched_observation_cannot_be_logged_as_success(
    source: ObservationSource, validity: bool
) -> None:
    row = PairedObservationRow(
        source=source,
        timestamp=0.0,
        sample_index=0,
        attitude=(1.0, 0.0, 0.0, 0.0),
        angular_velocity=(0.0, 0.0, 0.0),
        observation_age=0.0,
        validity=validity,
        step=0,
    )
    with pytest.raises(PairedObservationAuditError):
        PairedLog(
            meta=PairedMeta(
                "pair", ObservationSource.ESTIMATED, "hash", REVISION,
                "tree", True, FINGERPRINT, "p", "c", "a",
            ),
            observations=(row,),
            controls=(),
            truth=(),
            audit=PairedAudit(source_transition=(False,)),
        )


def test_both_legacy_result_shapes_map_to_one_schema_without_simulation(
    params: QuadParams, simulation_params: SimulationParams
) -> None:
    ideal, _estimated, ideal_descriptor, estimated_descriptor = _prepared(
        params, simulation_params
    )
    initial = stationary_state(altitude_m=ideal.config.initial_altitude_m)
    step = SimulationStep(step_index=0, time_s=0.0, dt_physics_s=ideal.spec.dt_physics_s)
    outcome = StepOutcome(
        step=step,
        state=initial.as_vector(),
        sampled=True,
        controlled=True,
        quaternion_norm_error_before=0.0,
        quaternion_norm_error_after=0.0,
    )
    simulation = SimulationLog(
        outcomes=(outcome,),
        final_state=initial.as_vector(),
        quad_params_sha256=ideal_descriptor.quad_params_sha256,
        simulation_params_sha256=ideal_descriptor.simulation_params_sha256,
        git_commit=REVISION,
    )
    command = RotorCommand(np.ones(params.frame.rotor_count))
    controller_output = cast(ControlStep, object())
    mixer_output = object()
    ideal_raw = ClosedLoopSimulationLog(
        simulation=simulation,
        observations=(ObservationTrace(0, 0.0, "IDEAL_BENCHMARK", True),),
        controls=(ControlTrace(0, 0.0, ideal.reference, controller_output),),
        actuators=(
            ActuatorTrace(
                0,
                mixer_output,
                SimpleNamespace(command=command, status="accepted", reason=None),
            ),
        ),
        plant_steps=(),
        random_seed=ideal_descriptor.seed,
    )
    partial = ControllerObservation(
        state=initial,
        timestamp=0.0,
        sample_index=0,
        validity=False,
        source=ObservationSource.ESTIMATED,
        field_validity=ObservationValidity(
            position=FieldValidity.INVALID,
            velocity=FieldValidity.INVALID,
            attitude=FieldValidity.VALID,
            angular_velocity=FieldValidity.VALID,
        ),
    )
    adapted = ConsumerObservationAdapter.adapt(
        partial, ConsumerObservationProfile.ATTITUDE_INNER_LOOP
    )
    assert adapted.state_view is not None
    estimated_raw = EstimatedAttitudeLoopResult(
        simulation=simulation,
        contexts=(),
        observations=(partial,),
        accepted_views=(adapted.state_view,),
        controls=(controller_output,),
        control_traces=(
            EstimatedControlTrace(0, 0.0, controller_output, mixer_output, command),
        ),
    )

    ideal_log = adapt_ideal_log(ideal_raw, descriptor=ideal_descriptor, initial_state=initial)
    estimated_log = adapt_estimated_log(estimated_raw, descriptor=estimated_descriptor)
    schema = PairedLogSchema()
    for paired_log in (ideal_log, estimated_log):
        assert (
            len(paired_log.observations)
            == len(paired_log.controls)
            == len(paired_log.truth)
            == 1
        )
        require_complete_record(paired_log.observations[0], schema.observation)
        require_complete_record(paired_log.controls[0], schema.control)
        require_complete_record(paired_log.truth[0], schema.plant_truth)
        require_complete_record(
            paired_log.audit, schema.audit,
            nullable_fields=frozenset(("failure_step", "failure_reason")),
        )
        assert paired_log.meta.code_revision == REVISION
        assert paired_log.audit.fallback_count == 0
    assert ideal_log.observations[0].source is ObservationSource.IDEAL_BENCHMARK
    assert estimated_log.observations[0].source is ObservationSource.ESTIMATED
