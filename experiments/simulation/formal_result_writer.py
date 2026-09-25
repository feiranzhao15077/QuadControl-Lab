"""Atomic, log-only persistence for a formal paired experiment."""

from __future__ import annotations

import json
import os
import re
import tempfile
from dataclasses import fields, is_dataclass
from enum import Enum
from math import isclose, isfinite
from pathlib import Path
from typing import Any

import numpy as np

from core.contracts import ImuMeasurement, ObservationSource
from experiments.simulation.formal_estimator_preflight import InitialMeasurementProvenance
from experiments.simulation.formal_result_schema import FormalFailureRecord
from experiments.simulation.paired_logging import (
    PairedAudit,
    PairedControlRow,
    PairedLog,
    PairedMeta,
    PairedObservationRow,
    PairedTruthRow,
    require_complete_record,
)
from experiments.simulation.paired_protocol import PairedLogSchema
from experiments.simulation.paired_run_descriptor import PairRunDescriptor

__all__ = ["FormalResultSchemaError", "FormalResultWriter"]

_IDEAL_MODE = "IDEAL_BENCHMARK"
_ESTIMATED_MODE = "ESTIMATED_ATTITUDE_LOOP"
_ARM_FILES = (_IDEAL_MODE + ".json", _ESTIMATED_MODE + ".json")
_EXPERIMENT_ID = re.compile(r"[A-Za-z0-9][A-Za-z0-9._-]*\Z")


class FormalResultSchemaError(ValueError):
    """A descriptor, log, or audit cannot be published as a formal result."""


def _mode(source: ObservationSource) -> str:
    if source is ObservationSource.IDEAL_BENCHMARK:
        return _IDEAL_MODE
    if source is ObservationSource.ESTIMATED:
        return _ESTIMATED_MODE
    raise FormalResultSchemaError("formal result has an unsupported observation source")


def _json_value(value: Any) -> Any:
    """Convert known record values without accepting NaN or opaque objects."""
    if isinstance(value, Enum):
        return value.value
    if isinstance(value, np.ndarray):
        return _json_value(value.tolist())
    if isinstance(value, np.generic):
        return _json_value(value.item())
    if is_dataclass(value) and not isinstance(value, type):
        return {field.name: _json_value(getattr(value, field.name)) for field in fields(value)}
    if isinstance(value, dict):
        if any(not isinstance(key, str) for key in value):
            raise FormalResultSchemaError("result mapping keys must be strings")
        return {key: _json_value(item) for key, item in value.items()}
    if isinstance(value, (tuple, list)):
        return [_json_value(item) for item in value]
    if isinstance(value, float):
        if not isfinite(value):
            raise FormalResultSchemaError("non-finite result value")
        return value
    if isinstance(value, (str, int, bool)) or value is None:
        return value
    raise FormalResultSchemaError(f"unsupported result value: {type(value).__name__}")


def _validate_pair(ideal: PairRunDescriptor, estimated: PairRunDescriptor) -> None:
    if not isinstance(ideal, PairRunDescriptor) or not isinstance(estimated, PairRunDescriptor):
        raise FormalResultSchemaError("both pair descriptors are required")
    if ideal.observation_source is not ObservationSource.IDEAL_BENCHMARK:
        raise FormalResultSchemaError("IDEAL descriptor has the wrong source")
    if estimated.observation_source is not ObservationSource.ESTIMATED:
        raise FormalResultSchemaError("ESTIMATED descriptor has the wrong source")
    if any(
        getattr(ideal, field.name) != getattr(estimated, field.name)
        for field in fields(PairRunDescriptor)
        if field.name != "observation_source"
    ):
        raise FormalResultSchemaError("paired descriptor fixed fields differ")
    if _EXPERIMENT_ID.fullmatch(ideal.experiment_id) is None or ideal.experiment_id in {
        ".", ".."
    }:
        raise FormalResultSchemaError("experiment ID is not a safe directory name")
    if re.fullmatch(r"[0-9a-fA-F]{40,64}", ideal.code_revision) is None:
        raise FormalResultSchemaError("formal result requires a full Git commit hash")


def _validate_initialization(provenance: InitialMeasurementProvenance | None) -> dict[str, Any]:
    if provenance is None or not isinstance(provenance, InitialMeasurementProvenance):
        raise FormalResultSchemaError("ESTIMATED result requires t0 IMU provenance")
    if (
        provenance.source is not ObservationSource.ESTIMATED
        or provenance.physics_step_index != 0
        or provenance.committed_state_step_index != 0
        or provenance.held_input_step_index != -1
        or provenance.measurement_timestamp != 0.0
        or provenance.measurement_type is not ImuMeasurement
    ):
        raise FormalResultSchemaError("ESTIMATED t0 IMU provenance is invalid")
    return {
        "source": provenance.source.value,
        "physics_step_index": 0,
        "committed_state_step_index": 0,
        "held_input_step_index": -1,
        "measurement_timestamp": 0.0,
        "measurement_type": "ImuMeasurement",
    }


def _validate_log(log: PairedLog, descriptor: PairRunDescriptor) -> None:
    if not isinstance(log, PairedLog):
        raise FormalResultSchemaError("arm success requires a PairedLog")
    if not isinstance(log.meta, PairedMeta) or not isinstance(log.audit, PairedAudit):
        raise FormalResultSchemaError("paired log metadata or audit is missing")
    schema = PairedLogSchema()
    try:
        require_complete_record(log.meta, schema.meta)
        require_complete_record(
            log.audit, schema.audit,
            nullable_fields=frozenset(("failure_step", "failure_reason")),
        )
        for observation_row in log.observations:
            require_complete_record(observation_row, schema.observation)
        for control_row in log.controls:
            require_complete_record(control_row, schema.control)
        for truth_row in log.truth:
            require_complete_record(truth_row, schema.plant_truth)
        PairedLog(log.meta, tuple(log.observations), tuple(log.controls),
                  tuple(log.truth), log.audit)
    except (AttributeError, TypeError, ValueError) as error:
        raise FormalResultSchemaError("paired log schema is incomplete or invalid") from error
    meta = log.meta
    expected = {
        "experiment_id": descriptor.experiment_id,
        "source": descriptor.observation_source,
        "config_hash": descriptor.configuration_hash,
        "code_revision": descriptor.code_revision,
        "code_tree_sha256": descriptor.code_tree_sha256,
        "worktree_dirty": descriptor.worktree_dirty,
        "environment_fingerprint": descriptor.environment_fingerprint,
        "plant_hash": descriptor.plant_hash,
        "controller_hash": descriptor.controller_hash,
        "actuator_hash": descriptor.actuator_hash,
    }
    if any(getattr(meta, name) != value for name, value in expected.items()):
        raise FormalResultSchemaError("paired log metadata differs from descriptor")
    if descriptor.worktree_dirty:
        raise FormalResultSchemaError("successful formal result requires a clean source tree")
    if log.audit.failure_reason is not None or log.audit.failure_event is not None:
        raise FormalResultSchemaError("successful arm contains a failure audit")
    if not isclose(
        len(log.truth) * descriptor.dt_physics_s, descriptor.horizon_s,
        rel_tol=1e-12, abs_tol=1e-12,
    ):
        raise FormalResultSchemaError("truth trajectory does not cover the frozen horizon")


def _step_rows(log: PairedLog, descriptor: PairRunDescriptor) -> list[dict[str, Any]]:
    controls: dict[int, tuple[PairedObservationRow, PairedControlRow]] = {}
    for accepted_observation, accepted_control in zip(
        log.observations, log.controls, strict=True
    ):
        step = accepted_observation.step
        if (
            type(step) is not int
            or step in controls
            or step < 0
            or step >= len(log.truth)
            or type(accepted_control.control_step_index) is not int
            or accepted_control.control_step_index != step
            or type(accepted_observation.sample_index) is not int
            or type(accepted_observation.validity) is not bool
            or accepted_observation.source is not descriptor.observation_source
            or accepted_observation.timestamp
            != accepted_observation.sample_index * descriptor.dt_physics_s
            or accepted_control.timestamp != step * descriptor.dt_physics_s
            or accepted_observation.observation_age
            != accepted_control.timestamp - accepted_observation.timestamp
            or not accepted_observation.validity
        ):
            raise FormalResultSchemaError("control and observation step pairing is invalid")
        controls[step] = accepted_observation, accepted_control
    rows: list[dict[str, Any]] = []
    for step, truth in enumerate(log.truth):
        if (
            not isinstance(truth, PairedTruthRow)
            or type(truth.state_index) is not int
            or truth.state_index != step + 1
            or truth.timestamp != truth.state_index * descriptor.dt_physics_s
        ):
            raise FormalResultSchemaError("truth steps are missing or out of order")
        consumed = controls.get(step)
        observation = consumed[0] if consumed is not None else None
        control = consumed[1] if consumed is not None else None
        rows.append({
            "time": step * descriptor.dt_physics_s,
            "step_index": step,
            "source_mode": _mode(descriptor.observation_source),
            "observation_source": observation.source.value if observation else None,
            "observation_timestamp": observation.timestamp if observation else None,
            "sample_index": observation.sample_index if observation else None,
            "controller_input_validity": observation.validity if observation else None,
            "failure_state": None,
            "state_index": truth.state_index,
            "timestamp": truth.timestamp,
            "truth_state_index": truth.state_index,
            "truth_timestamp": truth.timestamp,
            "attitude_truth": truth.true_attitude,
            "angular_velocity_truth": truth.true_angular_velocity,
            "observation_age": observation.observation_age if observation else None,
            "attitude": observation.attitude if observation else None,
            "angular_velocity": observation.angular_velocity if observation else None,
            "controller_output": control.controller_output if control else None,
            "mixer_output": control.mixer_output if control else None,
            "actuator_command": control.actuator_command if control else None,
        })
    return rows


def _audit_payload(
    *, status: str, audit: PairedAudit | None = None, failed_side: str | None = None,
    phase: str | None = None, step: int | None = None,
    timestamp: float | None = None, reason: str | None = None,
) -> dict[str, Any]:
    return {
        "status": status,
        "fallback_count": audit.fallback_count if audit else 0,
        "rejection_count": audit.rejection_count if audit else 0,
        "invalid_observation_count": audit.invalid_observation_count if audit else 0,
        "source_transition": audit.source_transition if audit else (),
        "failed_side": failed_side,
        "failure_phase": phase,
        "failure_step": step,
        "failure_timestamp": timestamp,
        "failure_reason": reason,
    }


class FormalResultWriter:
    """Build one pair record from existing logs and publish it by one directory rename."""

    def __init__(
        self, *, output_root: Path, ideal: PairRunDescriptor,
        estimated: PairRunDescriptor,
    ) -> None:
        _validate_pair(ideal, estimated)
        self._root = Path(output_root)
        self._descriptors = {
            ObservationSource.IDEAL_BENCHMARK: ideal,
            ObservationSource.ESTIMATED: estimated,
        }
        self._records: dict[ObservationSource, dict[str, Any]] = {}
        self._published: Path | None = None

    @classmethod
    def begin_pair(
        cls, *, output_root: Path, ideal: PairRunDescriptor,
        estimated: PairRunDescriptor,
    ) -> FormalResultWriter:
        """Validate pair identity without starting a simulation or writing a file."""
        return cls(output_root=output_root, ideal=ideal, estimated=estimated)

    def record_arm_success(
        self, *, source: ObservationSource, log: PairedLog,
        initialization_provenance: InitialMeasurementProvenance | None = None,
    ) -> None:
        """Accept one complete existing arm log; publication waits for both arms."""
        self._require_open(source)
        descriptor = self._descriptors[source]
        _validate_log(log, descriptor)
        trajectory = _step_rows(log, descriptor)
        if source is ObservationSource.ESTIMATED:
            initialization = _validate_initialization(initialization_provenance)
        elif initialization_provenance is not None:
            raise FormalResultSchemaError("IDEAL arm has no estimator initialization")
        else:
            initialization = None
        record = self._arm_record(
            descriptor, _audit_payload(status="SUCCEEDED", audit=log.audit),
            trajectory, initialization
        )
        _json_value(record)
        self._records[source] = record

    def record_arm_failure(
        self, *, record: FormalFailureRecord,
        partial_truth: tuple[PairedTruthRow, ...] = (),
        initialization_provenance: InitialMeasurementProvenance | None = None,
    ) -> Path:
        """Persist a failed arm audit immediately, including an empty trajectory."""
        if not isinstance(record, FormalFailureRecord):
            raise FormalResultSchemaError("arm failure requires FormalFailureRecord")
        source = record.descriptor.observation_source
        self._require_open(source)
        if record.descriptor != self._descriptors[source]:
            raise FormalResultSchemaError("failure descriptor differs from pair identity")
        event = record.audit.failure_event
        if event is None:
            raise FormalResultSchemaError("arm failure needs a named failure phase")
        _validate_failure_fields(
            event.stage, record.audit.failure_reason,
            event.step_index, event.timestamp,
        )
        trajectory = _partial_truth_rows(partial_truth, record.descriptor, event.step_index)
        if source is ObservationSource.ESTIMATED:
            initialization = (
                _validate_initialization(initialization_provenance)
                if initialization_provenance is not None else None
            )
        elif initialization_provenance is not None:
            raise FormalResultSchemaError("IDEAL arm has no estimator initialization")
        else:
            initialization = None
        audit = _audit_payload(
            status="FAILED", audit=record.audit, failed_side=_mode(source),
            phase=event.stage, step=event.step_index, timestamp=event.timestamp,
            reason=record.audit.failure_reason,
        )
        self._records[source] = self._arm_record(
            record.descriptor, audit, trajectory, initialization
        )
        return self._publish(
            status="FAILED", failed_side=_mode(source), phase=event.stage,
            step=event.step_index, timestamp=event.timestamp,
            reason=record.audit.failure_reason, audit=record.audit,
        )

    def record_preflight_failure(
        self, *, phase: str, reason: str,
        failed_side: ObservationSource | None = None,
        step: int | None = None, timestamp: float | None = None,
    ) -> Path:
        """Persist the failed pair audit even when neither arm has begun."""
        if self._published is not None or self._records:
            raise FormalResultSchemaError("preflight failure must precede arm records")
        _validate_failure_fields(phase, reason, step, timestamp)
        return self._publish(
            status="FAILED", failed_side=_mode(failed_side) if failed_side else "PAIR",
            phase=phase, step=step, timestamp=timestamp, reason=reason,
        )

    def finalize_pair(self) -> Path:
        """Publish both successful arms only after complete validation."""
        if self._published is not None:
            raise FormalResultSchemaError("pair result has already been published")
        if set(self._records) != set(self._descriptors):
            raise FormalResultSchemaError("both successful arm logs are required")
        if any(record["audit"]["status"] != "SUCCEEDED" for record in self._records.values()):
            raise FormalResultSchemaError("failed arm cannot finalize as success")
        return self._publish(
            status="SUCCEEDED", failed_side=None, phase=None, step=None,
            timestamp=None, reason=None,
        )

    def _require_open(self, source: ObservationSource) -> None:
        if self._published is not None:
            raise FormalResultSchemaError("pair result has already been published")
        if source not in self._descriptors or source in self._records:
            raise FormalResultSchemaError("arm source is missing or already recorded")

    @staticmethod
    def _arm_record(
        descriptor: PairRunDescriptor, audit: dict[str, Any],
        trajectory: list[dict[str, Any]], initialization: dict[str, Any] | None,
    ) -> dict[str, Any]:
        return {
            "metadata": {
                "experiment_id": descriptor.experiment_id,
                "commit_hash": descriptor.code_revision,
                "git_revision": descriptor.code_revision,
                "dirty_state": descriptor.worktree_dirty,
                "code_tree_sha256": descriptor.code_tree_sha256,
                "environment_fingerprint": descriptor.environment_fingerprint,
                "configuration_hash": descriptor.configuration_hash,
                "plant_hash": descriptor.plant_hash,
                "controller_hash": descriptor.controller_hash,
                "actuator_hash": descriptor.actuator_hash,
                "initial_state_hash": descriptor.initial_state_hash,
                "reference_hash": descriptor.reference_hash,
                "quad_params_sha256": descriptor.quad_params_sha256,
                "simulation_params_sha256": descriptor.simulation_params_sha256,
            },
            "experiment": {
                "source": descriptor.observation_source.value,
                "source_mode": _mode(descriptor.observation_source),
                "observation_source": descriptor.observation_source.value,
                "seed": descriptor.seed,
                "dt_physics_s": descriptor.dt_physics_s,
                "dt_control_s": descriptor.dt_control_s,
                "dt_sensor_s": descriptor.dt_sensor_s,
                "horizon_s": descriptor.horizon_s,
            },
            "initialization": initialization,
            "audit": audit,
            "trajectory": trajectory,
        }

    def _publish(
        self, *, status: str, failed_side: str | None, phase: str | None,
        step: int | None, timestamp: float | None, reason: str | None,
        audit: PairedAudit | None = None,
    ) -> Path:
        if self._published is not None:
            raise FormalResultSchemaError("pair result has already been published")
        ideal = self._descriptors[ObservationSource.IDEAL_BENCHMARK]
        if status == "SUCCEEDED" and ideal.worktree_dirty:
            raise FormalResultSchemaError("successful formal pair requires clean source")
        manifest = {
            "experiment_id": ideal.experiment_id,
            "status": status,
            "descriptors": {
                _mode(source): descriptor for source, descriptor in self._descriptors.items()
            },
            "audit": _audit_payload(
                status=status, audit=audit, failed_side=failed_side, phase=phase,
                step=step, timestamp=timestamp, reason=reason,
            ),
        }
        records = {
            source: self._records.get(source) or self._arm_record(
                descriptor, _audit_payload(status="NOT_RUN"), [], None
            )
            for source, descriptor in self._descriptors.items()
        }
        payloads = {
            "manifest.json": manifest,
            _ARM_FILES[0]: records[ObservationSource.IDEAL_BENCHMARK],
            _ARM_FILES[1]: records[ObservationSource.ESTIMATED],
        }
        encoded = {
            name: json.dumps(_json_value(payload), sort_keys=True, indent=2, allow_nan=False)
            for name, payload in payloads.items()
        }
        self._root.mkdir(parents=True, exist_ok=True)
        destination = self._root / ideal.experiment_id
        if destination.exists():
            raise FileExistsError(f"formal pair result already exists: {destination}")
        temporary = Path(tempfile.mkdtemp(prefix=".formal-pair-", dir=self._root))
        try:
            for name, content in encoded.items():
                self._write_json(temporary / name, content)
            os.rename(temporary, destination)
        except Exception:
            for name in payloads:
                (temporary / name).unlink(missing_ok=True)
            temporary.rmdir()
            raise
        self._published = destination
        return destination

    @staticmethod
    def _write_json(path: Path, content: str) -> None:
        with path.open("w", encoding="utf-8", newline="\n") as stream:
            stream.write(content)
            stream.write("\n")
            stream.flush()
            os.fsync(stream.fileno())


def _validate_failure_position(step: int | None, timestamp: float | None) -> None:
    if step is not None and (type(step) is not int or step < 0):
        raise FormalResultSchemaError("failure step must be a non-negative integer or null")
    if timestamp is not None and (
        type(timestamp) not in (int, float)
        or not isfinite(timestamp)
        or timestamp < 0.0
    ):
        raise FormalResultSchemaError("failure timestamp must be finite and non-negative")


def _validate_failure_fields(
    phase: str, reason: str | None, step: int | None, timestamp: float | None
) -> None:
    if not isinstance(phase, str) or not phase.strip():
        raise FormalResultSchemaError("failure phase is required")
    if not isinstance(reason, str) or not reason.strip():
        raise FormalResultSchemaError("failure reason is required")
    _validate_failure_position(step, timestamp)


def _partial_truth_rows(
    truth: tuple[PairedTruthRow, ...], descriptor: PairRunDescriptor,
    failure_step: int | None,
) -> list[dict[str, Any]]:
    rows: list[dict[str, Any]] = []
    for step, item in enumerate(truth):
        if (
            not isinstance(item, PairedTruthRow)
            or item.state_index != step + 1
            or item.timestamp != item.state_index * descriptor.dt_physics_s
        ):
            raise FormalResultSchemaError("partial truth trajectory is not a committed prefix")
        rows.append({
            "time": step * descriptor.dt_physics_s,
            "step_index": step,
            "source_mode": _mode(descriptor.observation_source),
            "observation_source": None,
            "observation_timestamp": None,
            "sample_index": None,
            "controller_input_validity": None,
            "failure_state": "FAILED" if step == failure_step else None,
            "state_index": item.state_index,
            "timestamp": item.timestamp,
            "truth_state_index": item.state_index,
            "truth_timestamp": item.timestamp,
            "attitude_truth": item.true_attitude,
            "angular_velocity_truth": item.true_angular_velocity,
            "observation_age": None,
            "attitude": None,
            "angular_velocity": None,
            "controller_output": None,
            "mixer_output": None,
            "actuator_command": None,
        })
    return rows
