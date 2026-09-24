"""Phase 3.3 formal protocol guards; no paired runner is executed."""

from __future__ import annotations

from dataclasses import fields, replace
from pathlib import Path

import pytest

from core.contracts import ObservationProviderStatus, ObservationSource
from core.params import QuadParams, SimulationParams
from experiments.simulation.baseline import BaselineScenario
from experiments.simulation.environment_fingerprint import capture_environment_fingerprint
from experiments.simulation.paired_configuration import (
    PairedExperimentConfig,
    build_paired_experiments,
)
from experiments.simulation.paired_logging import (
    PairedAudit,
    PairedControlRow,
    PairedMeta,
    PairedObservationRow,
    PairedTruthRow,
)
from experiments.simulation.paired_protocol import PairedLogSchema, PairedObservationProtocol
from experiments.simulation.paired_run_descriptor import build_pair_descriptors
from experiments.simulation.paired_runner import PairedRunner

pytestmark = pytest.mark.unit


def _prepared(params: QuadParams, simulation_params: SimulationParams):
    config = PairedExperimentConfig(params, simulation_params, BaselineScenario.HOVER)
    ideal, estimated = build_paired_experiments(config)
    descriptors = build_pair_descriptors(ideal, estimated)
    return ideal, estimated, *descriptors


def test_formal_pair_differs_only_in_observation_source(
    params: QuadParams, simulation_params: SimulationParams
) -> None:
    ideal, estimated, left, right = _prepared(params, simulation_params)
    differences = {
        field.name for field in fields(left)
        if getattr(left, field.name) != getattr(right, field.name)
    }
    assert differences == {"observation_source"}
    assert ideal.config is estimated.config
    assert ideal.initial_state is estimated.initial_state
    assert ideal.spec is estimated.spec
    assert ideal.reference is estimated.reference
    assert estimated.runner._provider.status is ObservationProviderStatus.UNINITIALIZED
    assert left.environment_fingerprint == right.environment_fingerprint
    assert left.environment_fingerprint.sha256 == right.environment_fingerprint.sha256
    assert left.observation_source is ObservationSource.IDEAL_BENCHMARK
    assert right.observation_source is ObservationSource.ESTIMATED


def test_fallback_remains_illegal() -> None:
    protocol = PairedObservationProtocol()
    assert protocol.independent_variables == ("observation_source",)
    assert protocol.fallback_enabled is False
    with pytest.raises(ValueError, match="fallback"):
        PairedObservationProtocol(fallback_enabled=True)


def test_formal_log_schema_exposes_required_fields() -> None:
    schema = PairedLogSchema()
    required = (
        (PairedMeta, schema.meta, {
            "experiment_id", "git_revision", "dirty_state", "configuration_hash",
            "environment_fingerprint",
        }),
        (PairedObservationRow, schema.observation, {
            "source", "timestamp", "sample_index", "observation_age", "validity",
        }),
        (PairedTruthRow, schema.plant_truth, {
            "attitude_truth", "angular_velocity_truth",
        }),
        (PairedControlRow, schema.control, {
            "controller_output", "mixer_output", "actuator_command",
        }),
        (PairedAudit, schema.audit, {
            "fallback_count", "rejection_count", "failure_step", "failure_reason",
        }),
    )
    for record_type, schema_fields, names in required:
        assert names.issubset(schema_fields)
        assert all(hasattr(record_type, name) for name in names)


def test_environment_fingerprint_records_runtime_without_importing_simulation() -> None:
    fingerprint = capture_environment_fingerprint()
    assert fingerprint.python_version
    assert fingerprint.platform
    versions = dict(fingerprint.dependencies)
    assert versions["numpy"]
    assert versions["PyYAML"]
    assert "scipy" in versions
    assert len(fingerprint.sha256) == 64
    assert fingerprint == capture_environment_fingerprint()


@pytest.mark.parametrize("changed", ["configuration_hash", "plant_hash", "environment"])
def test_mismatched_descriptor_blocks_execution(
    params: QuadParams, simulation_params: SimulationParams, changed: str
) -> None:
    ideal, estimated, left, right = _prepared(params, simulation_params)
    if changed == "environment":
        altered = replace(
            right,
            environment_fingerprint=replace(
                right.environment_fingerprint, python_version="0.0.0"
            ),
        )
    else:
        altered = replace(right, **{changed: "0" * 64})
    with pytest.raises(ValueError):
        PairedRunner(
            ideal=ideal,
            estimated=estimated,
            ideal_descriptor=left,
            estimated_descriptor=altered,
        )
    assert ideal.controller.step_count == estimated.controller.step_count == 0


def test_formal_document_names_source_mapping_and_execution_gate() -> None:
    document = (
        Path(__file__).resolve().parents[2]
        / "docs/experiments/phase3_formal_paired_experiment_protocol.md"
    ).read_text(encoding="utf-8")
    for phrase in (
        "ESTIMATED_ATTITUDE_LOOP", "ObservationSource.ESTIMATED",
        "environment_fingerprint", "fallback_count", "Protocol Ready",
    ):
        assert phrase in document
