"""Immutable identity for the one formal Layer A controlled-input execution."""

from __future__ import annotations

import hashlib
from dataclasses import asdict, dataclass
from typing import Any

from experiments.simulation.environment_fingerprint import EnvironmentFingerprint
from experiments.simulation.estimator_diagnostic_schema import DIAGNOSTIC_SCHEMA_VERSION
from experiments.simulation.layer_a_controlled_input import (
    LAYER_A1_GRAVITY_CONSISTENT,
    LAYER_A2_BODY_Z_DIRECTION,
    LayerADescriptor,
)
from experiments.simulation.layer_a_result_schema import (
    CRITERION_IDENTITY,
    DESCRIPTOR_HASHES,
    EXPERIMENT_TYPE,
    HARNESS_COMMIT,
    INSTRUMENTATION_COMMIT,
    INSTRUMENTATION_SOURCE_SHA256,
    SCHEMA_VERSION,
    canonical_json_bytes,
)

PERSISTENCE_COMMIT = "13956e7b099513ec0233c881c44398483a34bf31"
_IDENTITY_FIELDS = frozenset({
    "experiment_type", "execution_commit", "persistence_commit", "harness_commit",
    "instrumentation_commit", "instrumentation_source_sha256",
    "result_schema_version", "diagnostic_schema_version", "environment_fingerprint",
    "a1_descriptor_hash", "a2_descriptor_hash", "criterion_identity",
})


def _full_sha(value: object, name: str, size: int = 40) -> None:
    if type(value) is not str or len(value) != size or any(
        char not in "0123456789abcdef" for char in value
    ):
        raise ValueError(f"{name} must be a full lowercase hexadecimal identity")


def generate_layer_a_experiment_id(payload: dict[str, Any]) -> str:
    """Canonical sorted UTF-8 JSON with final LF; first 16 SHA-256 hex digits."""
    if type(payload) is not dict or set(payload) != _IDENTITY_FIELDS:
        raise ValueError("Layer A identity payload fields are incomplete or unexpected")
    for name in ("execution_commit", "persistence_commit", "harness_commit",
                 "instrumentation_commit"):
        _full_sha(payload[name], name)
    for name in ("instrumentation_source_sha256", "a1_descriptor_hash",
                 "a2_descriptor_hash"):
        _full_sha(payload[name], name, 64)
    if any(not payload[name] for name in (
        "experiment_type", "result_schema_version", "diagnostic_schema_version",
        "criterion_identity", "environment_fingerprint"
    )):
        raise ValueError("Layer A identity contains an empty field")
    encoded = canonical_json_bytes(payload)
    return "phase3-layer-a-" + hashlib.sha256(encoded).hexdigest()[:16]


@dataclass(frozen=True, slots=True)
class FormalLayerAExecutionDescriptor:
    experiment_id: str
    execution_commit: str
    environment_fingerprint: EnvironmentFingerprint
    a1_descriptor: LayerADescriptor
    a2_descriptor: LayerADescriptor
    persistence_commit: str = PERSISTENCE_COMMIT
    harness_commit: str = HARNESS_COMMIT
    instrumentation_commit: str = INSTRUMENTATION_COMMIT
    instrumentation_source_sha256: str = INSTRUMENTATION_SOURCE_SHA256
    result_schema_version: str = SCHEMA_VERSION
    diagnostic_schema_version: str = DIAGNOSTIC_SCHEMA_VERSION
    criterion_identity: str = CRITERION_IDENTITY

    def identity_payload(self) -> dict[str, Any]:
        return {
            "experiment_type": EXPERIMENT_TYPE,
            "execution_commit": self.execution_commit,
            "persistence_commit": self.persistence_commit,
            "harness_commit": self.harness_commit,
            "instrumentation_commit": self.instrumentation_commit,
            "instrumentation_source_sha256": self.instrumentation_source_sha256,
            "result_schema_version": self.result_schema_version,
            "diagnostic_schema_version": self.diagnostic_schema_version,
            "environment_fingerprint": asdict(self.environment_fingerprint)
            | {"sha256": self.environment_fingerprint.sha256},
            "a1_descriptor_hash": self.a1_descriptor.input_sha256,
            "a2_descriptor_hash": self.a2_descriptor.input_sha256,
            "criterion_identity": self.criterion_identity,
        }

    @property
    def identity_sha256(self) -> str:
        return hashlib.sha256(canonical_json_bytes(self.identity_payload())).hexdigest()

    def __post_init__(self) -> None:
        _full_sha(self.execution_commit, "execution_commit")
        if not isinstance(self.environment_fingerprint, EnvironmentFingerprint):
            raise TypeError("environment fingerprint is required")
        if (
            self.persistence_commit != PERSISTENCE_COMMIT
            or self.harness_commit != HARNESS_COMMIT
            or self.instrumentation_commit != INSTRUMENTATION_COMMIT
            or self.instrumentation_source_sha256 != INSTRUMENTATION_SOURCE_SHA256
            or self.result_schema_version != SCHEMA_VERSION
            or self.diagnostic_schema_version != DIAGNOSTIC_SCHEMA_VERSION
            or self.criterion_identity != CRITERION_IDENTITY
        ):
            raise ValueError("Layer A execution descriptor has a frozen identity mismatch")
        if (
            not isinstance(self.a1_descriptor, LayerADescriptor)
            or not isinstance(self.a2_descriptor, LayerADescriptor)
            or self.a1_descriptor.case_id != LAYER_A1_GRAVITY_CONSISTENT
            or self.a2_descriptor.case_id != LAYER_A2_BODY_Z_DIRECTION
            or self.a1_descriptor.input_sha256 != DESCRIPTOR_HASHES[LAYER_A1_GRAVITY_CONSISTENT]
            or self.a2_descriptor.input_sha256 != DESCRIPTOR_HASHES[LAYER_A2_BODY_Z_DIRECTION]
        ):
            raise ValueError("Layer A case descriptor identity mismatch")
        if self.experiment_id != generate_layer_a_experiment_id(self.identity_payload()):
            raise ValueError("experiment_id differs from canonical execution identity")


def build_layer_a_execution_descriptor(
    *, execution_commit: str, environment_fingerprint: EnvironmentFingerprint,
) -> FormalLayerAExecutionDescriptor:
    a1 = LayerADescriptor(LAYER_A1_GRAVITY_CONSISTENT)
    a2 = LayerADescriptor(LAYER_A2_BODY_Z_DIRECTION)
    # Compute the ID from immutable fields without allowing a caller-supplied ID.
    payload = {
        "experiment_type": EXPERIMENT_TYPE,
        "execution_commit": execution_commit,
        "persistence_commit": PERSISTENCE_COMMIT,
        "harness_commit": HARNESS_COMMIT,
        "instrumentation_commit": INSTRUMENTATION_COMMIT,
        "instrumentation_source_sha256": INSTRUMENTATION_SOURCE_SHA256,
        "result_schema_version": SCHEMA_VERSION,
        "diagnostic_schema_version": DIAGNOSTIC_SCHEMA_VERSION,
        "environment_fingerprint": asdict(environment_fingerprint)
        | {"sha256": environment_fingerprint.sha256},
        "a1_descriptor_hash": a1.input_sha256,
        "a2_descriptor_hash": a2.input_sha256,
        "criterion_identity": CRITERION_IDENTITY,
    }
    return FormalLayerAExecutionDescriptor(
        experiment_id=generate_layer_a_experiment_id(payload),
        execution_commit=execution_commit,
        environment_fingerprint=environment_fingerprint,
        a1_descriptor=a1,
        a2_descriptor=a2,
    )
