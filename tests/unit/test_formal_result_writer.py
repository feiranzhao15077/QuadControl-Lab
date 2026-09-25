"""Synthetic writer records in pytest temporary directories; no simulation runs."""

from __future__ import annotations

import json
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace
from typing import cast

import numpy as np
import pytest

from controllers.pipeline import ControlStep
from core.contracts import ImuMeasurement, ObservationSource
from experiments.simulation.environment_fingerprint import EnvironmentFingerprint
from experiments.simulation.formal_estimator_preflight import InitialMeasurementProvenance
from experiments.simulation.formal_result_schema import FormalFailureRecord
from experiments.simulation.formal_result_writer import (
    FormalResultSchemaError,
    FormalResultWriter,
)
from experiments.simulation.paired_logging import (
    PairedAudit,
    PairedControlRow,
    PairedFailureEvent,
    PairedLog,
    PairedMeta,
    PairedObservationRow,
    PairedTruthRow,
)
from experiments.simulation.paired_run_descriptor import PairRunDescriptor
from simulation.motors import RotorCommand

pytestmark = pytest.mark.unit
_COMMIT = "76b767e2b1b1f8a44534ade700779baa5f007ec5"


def _descriptors() -> tuple[PairRunDescriptor, PairRunDescriptor]:
    fingerprint = EnvironmentFingerprint(
        python_version="3.11.0", platform="unit-test",
        dependencies=(("numpy", "1.26.0"), ("PyYAML", "6.0.0"), ("scipy", None)),
    )
    ideal = PairRunDescriptor(
        experiment_id="synthetic-pair", configuration_hash="a" * 64,
        plant_hash="b" * 64, controller_hash="c" * 64, actuator_hash="d" * 64,
        initial_state_hash="e" * 64, reference_hash="f" * 64,
        quad_params_sha256="1" * 64, simulation_params_sha256="2" * 64,
        code_revision=_COMMIT, code_tree_sha256="3" * 64,
        worktree_dirty=False, environment_fingerprint=fingerprint, seed=7,
        dt_physics_s=0.001, dt_control_s=0.001, dt_sensor_s=0.001,
        horizon_s=0.002, observation_source=ObservationSource.IDEAL_BENCHMARK,
    )
    return ideal, replace(ideal, observation_source=ObservationSource.ESTIMATED)


def _log(descriptor: PairRunDescriptor) -> PairedLog:
    metadata = PairedMeta(
        experiment_id=descriptor.experiment_id, source=descriptor.observation_source,
        config_hash=descriptor.configuration_hash, code_revision=descriptor.code_revision,
        code_tree_sha256=descriptor.code_tree_sha256,
        worktree_dirty=descriptor.worktree_dirty,
        environment_fingerprint=descriptor.environment_fingerprint,
        plant_hash=descriptor.plant_hash, controller_hash=descriptor.controller_hash,
        actuator_hash=descriptor.actuator_hash,
    )
    observation = PairedObservationRow(
        source=descriptor.observation_source, timestamp=0.0, sample_index=0,
        attitude=(1.0, 0.0, 0.0, 0.0), angular_velocity=(0.0, 0.0, 0.0),
        observation_age=0.0, validity=True, step=0,
    )
    control = PairedControlRow(
        control_step_index=0, timestamp=0.0,
        controller_output=cast(ControlStep, {"synthetic_command": 1.0}),
        mixer_output={"synthetic_allocation": 1.0},
        actuator_command=RotorCommand(rotor_speed_squared_radps2=np.ones(4)),
    )
    truth = (
        PairedTruthRow(1, 0.001, (1.0, 0.0, 0.0, 0.0), (0.0, 0.0, 0.0)),
        PairedTruthRow(2, 0.002, (1.0, 0.0, 0.0, 0.0), (0.0, 0.0, 0.0)),
    )
    return PairedLog(
        meta=metadata, observations=(observation,), controls=(control,), truth=truth,
        audit=PairedAudit(source_transition=(False,)),
    )


def _initialization() -> InitialMeasurementProvenance:
    return InitialMeasurementProvenance(
        source=ObservationSource.ESTIMATED, physics_step_index=0,
        committed_state_step_index=0, held_input_step_index=-1,
        measurement_timestamp=0.0, measurement_type=ImuMeasurement,
    )


def _ready_writer(tmp_path: Path) -> FormalResultWriter:
    ideal, estimated = _descriptors()
    writer = FormalResultWriter.begin_pair(
        output_root=tmp_path, ideal=ideal, estimated=estimated,
    )
    writer.record_arm_success(source=ObservationSource.IDEAL_BENCHMARK, log=_log(ideal))
    writer.record_arm_success(
        source=ObservationSource.ESTIMATED, log=_log(estimated),
        initialization_provenance=_initialization(),
    )
    return writer


def test_schema_and_every_physics_step_are_persisted(tmp_path: Path) -> None:
    location = _ready_writer(tmp_path).finalize_pair()
    manifest = json.loads((location / "manifest.json").read_text(encoding="utf-8"))
    assert manifest["status"] == "SUCCEEDED"
    assert manifest["experiment_id"] == "synthetic-pair"
    assert manifest["audit"]["fallback_count"] == 0
    for mode in ("IDEAL_BENCHMARK", "ESTIMATED_ATTITUDE_LOOP"):
        arm = json.loads((location / f"{mode}.json").read_text(encoding="utf-8"))
        assert arm["metadata"]["commit_hash"] == _COMMIT
        assert arm["metadata"]["configuration_hash"] == "a" * 64
        assert arm["metadata"]["environment_fingerprint"]["python_version"] == "3.11.0"
        assert arm["experiment"]["seed"] == 7
        assert arm["experiment"]["source"] in ("IDEAL_BENCHMARK", "ESTIMATED")
        assert arm["experiment"]["source_mode"] == mode
        assert arm["audit"]["source_transition"] == [False]
        assert len(arm["trajectory"]) == 2
        first, second = arm["trajectory"]
        assert first["step_index"] == 0 and first["time"] == 0.0
        assert first["observation_timestamp"] == 0.0
        assert first["sample_index"] == 0
        assert first["controller_input_validity"] is True
        assert first["failure_state"] is None
        assert second["step_index"] == 1 and second["time"] == 0.001
        assert second["observation_source"] is None
        assert second["controller_input_validity"] is None
        assert second["truth_timestamp"] == 0.002
        assert second["state_index"] == 2 and second["timestamp"] == 0.002
    estimated = json.loads((location / "ESTIMATED_ATTITUDE_LOOP.json").read_text())
    assert estimated["initialization"]["measurement_type"] == "ImuMeasurement"
    assert estimated["trajectory"][0]["observation_source"] == "ESTIMATED"


def test_atomic_directory_publication_cleans_failed_temp_write(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    writer = _ready_writer(tmp_path)
    original = writer._write_json
    calls = 0

    def fail_second_write(path: Path, content: str) -> None:
        nonlocal calls
        calls += 1
        if calls == 2:
            raise OSError("synthetic write failure")
        original(path, content)

    monkeypatch.setattr(writer, "_write_json", fail_second_write)
    with pytest.raises(OSError, match="synthetic write failure"):
        writer.finalize_pair()
    assert list(tmp_path.iterdir()) == []


def test_failure_record_persists_side_phase_step_time_and_reason(tmp_path: Path) -> None:
    ideal, estimated = _descriptors()
    writer = FormalResultWriter.begin_pair(
        output_root=tmp_path, ideal=ideal, estimated=estimated,
    )
    audit = PairedAudit(
        rejected_observation_count=1, invalid_observation_count=1,
        fallback_count=0, failure_reason="stale ESTIMATED observation",
        failure_event=PairedFailureEvent(
            ObservationSource.ESTIMATED, "control", 1, 0.001, 0,
            ObservationSource.ESTIMATED,
        ),
    )
    location = writer.record_arm_failure(
        record=FormalFailureRecord(descriptor=estimated, audit=audit),
    )
    manifest = json.loads((location / "manifest.json").read_text())
    assert manifest["status"] == "FAILED"
    assert manifest["audit"]["failed_side"] == "ESTIMATED_ATTITUDE_LOOP"
    assert manifest["audit"]["failure_phase"] == "control"
    assert manifest["audit"]["failure_step"] == 1
    assert manifest["audit"]["failure_timestamp"] == 0.001
    assert manifest["audit"]["failure_reason"] == "stale ESTIMATED observation"
    assert manifest["audit"]["fallback_count"] == 0
    assert manifest["audit"]["rejection_count"] == 1
    assert manifest["audit"]["invalid_observation_count"] == 1
    estimated_record = json.loads((location / "ESTIMATED_ATTITUDE_LOOP.json").read_text())
    assert estimated_record["audit"]["status"] == "FAILED"
    assert estimated_record["trajectory"] == []
    ideal_record = json.loads((location / "IDEAL_BENCHMARK.json").read_text())
    assert ideal_record["audit"]["status"] == "NOT_RUN"


def test_missing_required_field_and_mismatched_pair_are_rejected(tmp_path: Path) -> None:
    ideal, estimated = _descriptors()
    with pytest.raises(FormalResultSchemaError, match="fixed fields differ"):
        FormalResultWriter.begin_pair(
            output_root=tmp_path, ideal=ideal,
            estimated=replace(estimated, configuration_hash="0" * 64),
        )
    writer = FormalResultWriter.begin_pair(
        output_root=tmp_path, ideal=ideal, estimated=estimated,
    )
    incomplete = _log(ideal)
    object.__setattr__(
        incomplete, "observations",
        (SimpleNamespace(source=ObservationSource.IDEAL_BENCHMARK, timestamp=0.0),),
    )
    with pytest.raises(FormalResultSchemaError, match="schema is incomplete"):
        writer.record_arm_success(source=ObservationSource.IDEAL_BENCHMARK, log=incomplete)
    assert not tmp_path.exists() or list(tmp_path.iterdir()) == []


def test_preflight_failure_is_durable_without_arm_execution(tmp_path: Path) -> None:
    ideal, estimated = _descriptors()
    writer = FormalResultWriter.begin_pair(
        output_root=tmp_path, ideal=ideal, estimated=estimated,
    )
    location = writer.record_preflight_failure(
        phase="source_snapshot", reason="dirty worktree",
    )
    manifest = json.loads((location / "manifest.json").read_text())
    assert manifest["audit"]["failed_side"] == "PAIR"
    assert manifest["audit"]["failure_phase"] == "source_snapshot"
    assert manifest["audit"]["failure_step"] is None
    assert manifest["audit"]["failure_timestamp"] is None
    assert manifest["audit"]["failure_reason"] == "dirty worktree"
