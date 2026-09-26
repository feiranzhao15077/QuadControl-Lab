"""Separate, versioned in-memory schema for future mechanism diagnostics.

No result writer uses this schema. Truth may later be joined by the experiment
layer using the same committed SensorContext; estimator snapshots contain none.
"""

from __future__ import annotations

from dataclasses import dataclass

from core.contracts import ObservationSource
from estimation.attitude import AttitudeEstimatorDiagnosticSnapshot
from experiments.simulation.environment_fingerprint import EnvironmentFingerprint
from simulation.runner import SensorContext

__all__ = [
    "DIAGNOSTIC_SCHEMA_VERSION",
    "EstimatorDiagnosticEnvelope",
    "EstimatorDiagnosticEventRecord",
    "validate_diagnostic_event",
]

DIAGNOSTIC_SCHEMA_VERSION = "phase3.7.6a.estimator.v1"
_FROZEN_PROTOCOL_REVISION = "cf13a880b1a94fefc6483f9084baf0cda9e85301"
_PARENT_FILES = frozenset(
    {"manifest.json", "IDEAL_BENCHMARK.json", "ESTIMATED_ATTITUDE_LOOP.json"}
)


@dataclass(frozen=True, slots=True)
class EstimatorDiagnosticEnvelope:
    """Identity fields required before future diagnostic persistence is accepted."""

    instrumentation_code_revision: str
    instrumentation_source_sha256: str
    configuration_hash: str
    environment_fingerprint: EnvironmentFingerprint
    parent_experiment_id: str | None = None
    parent_artifact_hashes: tuple[tuple[str, str], ...] = ()
    parent_protocol_revision: str = _FROZEN_PROTOCOL_REVISION
    schema_version: str = DIAGNOSTIC_SCHEMA_VERSION

    def __post_init__(self) -> None:
        if self.schema_version != DIAGNOSTIC_SCHEMA_VERSION:
            raise ValueError("unexpected estimator diagnostic schema version")
        if not _hex_identity(self.instrumentation_code_revision, 40):
            raise ValueError("instrumentation_code_revision must be a full Git commit hash")
        if self.instrumentation_code_revision == _FROZEN_PROTOCOL_REVISION:
            raise ValueError("instrumentation commit cannot be the frozen protocol baseline")
        if self.parent_protocol_revision != _FROZEN_PROTOCOL_REVISION:
            raise ValueError("parent protocol revision must be the frozen baseline")
        if not _hex_identity(self.instrumentation_source_sha256, 64):
            raise ValueError("instrumentation_source_sha256 must be SHA-256")
        if not _hex_identity(self.configuration_hash, 64):
            raise ValueError("configuration_hash must be SHA-256")
        if not isinstance(self.environment_fingerprint, EnvironmentFingerprint):
            raise TypeError("environment_fingerprint is required")
        if self.parent_experiment_id is None:
            if self.parent_artifact_hashes:
                raise ValueError("parent experiment identity and artifact hashes must be paired")
        elif (
            not self.parent_experiment_id.strip()
            or {name for name, _hash in self.parent_artifact_hashes} != _PARENT_FILES
            or len(self.parent_artifact_hashes) != len(_PARENT_FILES)
            or any(not _hex_identity(digest, 64) for _name, digest in self.parent_artifact_hashes)
        ):
            raise ValueError("parent experiment requires three complete artifact hashes")


def _hex_identity(value: object, size: int) -> bool:
    return (
        isinstance(value, str)
        and len(value) == size
        and all(character in "0123456789abcdef" for character in value)
    )


@dataclass(frozen=True, slots=True)
class EstimatorDiagnosticEventRecord:
    """Join an estimator snapshot to context provenance without plant truth."""

    snapshot: AttitudeEstimatorDiagnosticSnapshot
    committed_state_step_index: int
    held_input_step_index: int
    source: ObservationSource

    @classmethod
    def from_context(
        cls, *, snapshot: AttitudeEstimatorDiagnosticSnapshot, context: SensorContext
    ) -> EstimatorDiagnosticEventRecord:
        validate_diagnostic_event(snapshot=snapshot, context=context)
        return cls(
            snapshot=snapshot,
            committed_state_step_index=context.committed_state_step_index,
            held_input_step_index=context.held_input_step_index,
            source=context.source,
        )

    def __post_init__(self) -> None:
        index = self.snapshot.sample_index
        if index is None or self.committed_state_step_index != index:
            raise ValueError("diagnostic record requires the committed sample index")
        if self.held_input_step_index != index - 1:
            raise ValueError("diagnostic record requires the preceding held input")
        if self.source is not ObservationSource.ESTIMATED:
            raise ValueError("diagnostic record source must be ESTIMATED")


def validate_diagnostic_event(
    *, snapshot: AttitudeEstimatorDiagnosticSnapshot, context: SensorContext
) -> None:
    """Check the experiment's provenance join without touching estimation state."""
    if snapshot.sample_index != context.physics_step_index:
        raise ValueError("diagnostic sample index does not match committed context")
    if snapshot.timestamp != context.time_s:
        raise ValueError("diagnostic timestamp does not match committed context")
    if context.committed_state_step_index != snapshot.sample_index:
        raise ValueError("diagnostic committed-state step does not match sample")
    if context.held_input_step_index != snapshot.sample_index - 1:
        raise ValueError("diagnostic held input does not precede sample")
    if context.source is not ObservationSource.ESTIMATED:
        raise ValueError("diagnostic context must be ESTIMATED")
