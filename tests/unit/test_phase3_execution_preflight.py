"""Formal execution gates and failure schema; no simulation is executed."""

from __future__ import annotations

from dataclasses import replace
from types import SimpleNamespace
from typing import cast

import numpy as np
import pytest

from core.contracts import (
    ControllerObservation,
    ImuMeasurement,
    ObservationProviderStatus,
    ObservationSource,
)
from core.params import QuadParams, SimulationParams
from core.state import stationary_state
from experiments.simulation import formal_run_preflight as preflight_module
from experiments.simulation import paired_run_descriptor as descriptor_module
from experiments.simulation.baseline import BaselineScenario
from experiments.simulation.formal_estimator_preflight import (
    validate_first_control_initialization,
    validate_t0_measurement,
)
from experiments.simulation.formal_result_schema import FormalFailureRecord
from experiments.simulation.formal_run_preflight import FormalRunPreflightError
from experiments.simulation.paired_configuration import (
    PairedExperimentConfig,
    build_paired_experiments,
)
from experiments.simulation.paired_logging import PairedAudit, PairedFailureEvent
from experiments.simulation.paired_run_descriptor import build_pair_descriptors
from experiments.simulation.paired_runner import PairedRunner
from simulation.clock import SimulationStep
from simulation.runner import SensorContext

pytestmark = pytest.mark.unit


def _paired(params: QuadParams, simulation_params: SimulationParams) -> PairedRunner:
    config = PairedExperimentConfig(params, simulation_params, BaselineScenario.HOVER)
    ideal, estimated = build_paired_experiments(config)
    left, right = build_pair_descriptors(ideal, estimated)
    return PairedRunner(
        ideal=ideal, estimated=estimated,
        ideal_descriptor=left, estimated_descriptor=right,
    )


def test_dirty_workspace_rejected(
    params: QuadParams, simulation_params: SimulationParams
) -> None:
    pair = _paired(params, simulation_params)
    assert pair._ideal_descriptor.worktree_dirty
    with pytest.raises(FormalRunPreflightError, match="clean Git worktree"):
        pair.preflight_formal()
    assert not pair._estimated.runner.formal_preflight_armed


def test_missing_source_fingerprint_rejected(
    params: QuadParams, simulation_params: SimulationParams,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    pair = _paired(params, simulation_params)
    pair._ideal_descriptor = replace(pair._ideal_descriptor, worktree_dirty=False)
    pair._estimated_descriptor = replace(pair._estimated_descriptor, worktree_dirty=False)
    revision = pair._ideal_descriptor.code_revision
    source_hash = pair._ideal_descriptor.code_tree_sha256
    monkeypatch.setattr(
        descriptor_module, "_code_provenance",
        lambda: (revision, source_hash, False),
    )
    monkeypatch.setattr(
        preflight_module, "_sources_absent_from_git",
        lambda: ("experiments/simulation/untracked.py",),
    )
    with pytest.raises(FormalRunPreflightError, match="absent from the Git snapshot"):
        pair.preflight_formal()


def test_uninitialized_estimator_rejected_at_first_control() -> None:
    step = SimulationStep(step_index=0, time_s=0.0, dt_physics_s=0.001)
    observation = ControllerObservation(
        state=stationary_state(), timestamp=0.0, validity=True,
        source=ObservationSource.ESTIMATED, sample_index=0,
    )
    context = cast(SensorContext, SimpleNamespace(
        source=ObservationSource.ESTIMATED, physics_step_index=0,
        committed_state_step_index=0, held_input_step_index=-1, time_s=0.0,
    ))
    measurement = ImuMeasurement(
        time_s=0.0, angular_velocity_body_radps=np.zeros(3),
        specific_force_body_mps2=np.zeros(3),
    )
    provenance = validate_t0_measurement(context=context, measurement=measurement)
    with pytest.raises(ValueError, match="initialized estimator"):
        validate_first_control_initialization(
            estimator_status=ObservationProviderStatus.UNINITIALIZED,
            provenance=provenance, observation=observation, control_step=step,
        )
    validate_first_control_initialization(
        estimator_status=ObservationProviderStatus.READY,
        provenance=provenance, observation=observation, control_step=step,
    )


def test_preinitialized_estimator_rejected_before_run(
    params: QuadParams, simulation_params: SimulationParams
) -> None:
    pair = _paired(params, simulation_params)
    pair._estimated.runner._provider.initialize(ImuMeasurement(
        time_s=0.0, angular_velocity_body_radps=np.zeros(3),
        specific_force_body_mps2=np.array([0.0, 0.0, 9.81]),
    ))
    with pytest.raises(ValueError, match="fresh UNINITIALIZED"):
        pair._estimated.runner.arm_formal_preflight()


def test_truth_injection_rejected() -> None:
    context = cast(SensorContext, SimpleNamespace(
        source=ObservationSource.ESTIMATED, physics_step_index=0,
        committed_state_step_index=0, held_input_step_index=-1, time_s=0.0,
    ))
    with pytest.raises(TypeError, match="IMU measurement"):
        validate_t0_measurement(context=context, measurement=stationary_state())


def test_failure_record_schema_valid(
    params: QuadParams, simulation_params: SimulationParams
) -> None:
    pair = _paired(params, simulation_params)
    descriptor = pair._estimated_descriptor
    audit = PairedAudit(
        fallback_count=0, rejected_observation_count=1,
        failure_reason="EstimatedObservationRejected: stale sample",
        failure_event=PairedFailureEvent(
            ObservationSource.ESTIMATED, "control", 0, 0.0, 0,
            ObservationSource.ESTIMATED,
        ),
    )
    record = FormalFailureRecord(descriptor=descriptor, audit=audit)
    assert record.audit.failure_step == 0
    assert record.descriptor.experiment_id
    with pytest.raises(ValueError, match="fallback"):
        FormalFailureRecord(descriptor, replace(audit, fallback_count=1))
    with pytest.raises(ValueError, match="failure reason"):
        FormalFailureRecord(descriptor, replace(audit, failure_reason=None))


def test_successful_formal_preflight_accepted_without_execution(
    params: QuadParams, simulation_params: SimulationParams,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    pair = _paired(params, simulation_params)
    pair._ideal_descriptor = replace(pair._ideal_descriptor, worktree_dirty=False)
    pair._estimated_descriptor = replace(pair._estimated_descriptor, worktree_dirty=False)
    revision = pair._ideal_descriptor.code_revision
    source_hash = pair._ideal_descriptor.code_tree_sha256
    monkeypatch.setattr(
        descriptor_module, "_code_provenance",
        lambda: (revision, source_hash, False),
    )
    monkeypatch.setattr(preflight_module, "_sources_absent_from_git", lambda: ())
    pair.preflight_formal()
    assert pair._estimated.runner.formal_preflight_armed
    assert pair._estimated.runner.initialization_provenance is None
    assert pair._ideal.controller.step_count == pair._estimated.controller.step_count == 0
    assert not pair._has_run
