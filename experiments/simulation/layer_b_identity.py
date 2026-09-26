"""Frozen parent and deterministic identity for a future Layer B replay."""

from __future__ import annotations

import hashlib
import json
from dataclasses import asdict, dataclass
from pathlib import Path
from types import MappingProxyType
from typing import Any

from experiments.simulation.environment_fingerprint import EnvironmentFingerprint
from experiments.simulation.estimator_diagnostic_schema import DIAGNOSTIC_SCHEMA_VERSION

SCHEMA_VERSION = "phase3.7.9.layer_b.v1"
PROTOCOL_COMMIT = "746e297dec4a9644b16af5a8cd88a977d54b9ff9"
PARENT_PROTOCOL_COMMIT = "cf13a880b1a94fefc6483f9084baf0cda9e85301"
INSTRUMENTATION_COMMIT = "64bb6f1bd7dd0103bc03a1317dbd8d4a286bd8b1"
CRITERION_IDENTITY = "phase3.7.8.layer_b.criteria.v1"
PARENT_EXPERIMENT_ID = "phase3-paired-attitude_step-f10822c4aecb"
PARENT_CONFIG_HASH = "f10822c4aecb63b6f82951f36aa875f9f71d7d6bdd9075be561bac31922c9eca"
PARENT_HASHES = MappingProxyType({
    "manifest.json": "98c1dd2d861adccd6633a7fc2a8644614e29e517e6e79e390fadc47db8b5e8a7",
    "IDEAL_BENCHMARK.json": "ace54199fc8b9e65c45bc8f037def161e2092dc25d988446e6b58cd3cb0dfd53",
    "ESTIMATED_ATTITUDE_LOOP.json": (
        "4a2fe35e45112cd7a59acf681dd794cc0abd47c4de8baac085201f6cd8e88951"
    ),
})
PARENT_ENVIRONMENT = {
    "python_version": "3.11.9",
    "platform": "Windows-10-10.0.26200-SP0",
    "dependencies": [["numpy", "2.4.6"], ["PyYAML", "6.0.3"], ["scipy", "1.17.1"]],
}


def canonical_bytes(value: Any) -> bytes:
    return (json.dumps(value, sort_keys=True, separators=(",", ":"),
                       ensure_ascii=False, allow_nan=False) + "\n").encode("utf-8")


def _sha(value: str, size: int) -> bool:
    return type(value) is str and len(value) == size and all(c in "0123456789abcdef" for c in value)


def verify_parent_artifacts(directory: Path) -> dict[str, Any]:
    """Read frozen files; never reconstruct the reference by running current code."""
    root = Path(directory)
    if {p.name for p in root.iterdir() if p.is_file()} != set(PARENT_HASHES):
        raise ValueError("parent artifact file set differs from frozen identity")
    for name, expected in PARENT_HASHES.items():
        if hashlib.sha256((root / name).read_bytes()).hexdigest() != expected:
            raise ValueError(f"parent artifact hash mismatch: {name}")
    manifest = json.loads((root / "manifest.json").read_text(encoding="utf-8"))
    estimated = json.loads((root / "ESTIMATED_ATTITUDE_LOOP.json").read_text(encoding="utf-8"))
    meta = estimated["metadata"]
    if (
        manifest["experiment_id"] != PARENT_EXPERIMENT_ID
        or meta["experiment_id"] != PARENT_EXPERIMENT_ID
        or meta["git_revision"] != PARENT_PROTOCOL_COMMIT
        or meta["configuration_hash"] != PARENT_CONFIG_HASH
        or meta["environment_fingerprint"] != PARENT_ENVIRONMENT
    ):
        raise ValueError("parent experiment identity differs from frozen protocol")
    return estimated


@dataclass(frozen=True, slots=True)
class LayerBExecutionDescriptor:
    experiment_id: str
    execution_commit: str
    environment_fingerprint: EnvironmentFingerprint
    protocol_commit: str = PROTOCOL_COMMIT
    instrumentation_commit: str = INSTRUMENTATION_COMMIT
    result_schema_version: str = SCHEMA_VERSION
    diagnostic_schema_version: str = DIAGNOSTIC_SCHEMA_VERSION
    parent_experiment_id: str = PARENT_EXPERIMENT_ID
    parent_protocol_commit: str = PARENT_PROTOCOL_COMMIT
    parent_config_hash: str = PARENT_CONFIG_HASH
    criterion_identity: str = CRITERION_IDENTITY

    def payload(self) -> dict[str, Any]:
        return {
            "execution_commit": self.execution_commit,
            "protocol_commit": self.protocol_commit,
            "instrumentation_commit": self.instrumentation_commit,
            "result_schema_version": self.result_schema_version,
            "diagnostic_schema_version": self.diagnostic_schema_version,
            "parent_experiment_id": self.parent_experiment_id,
            "parent_protocol_commit": self.parent_protocol_commit,
            "parent_config_hash": self.parent_config_hash,
            "parent_artifact_sha256": dict(PARENT_HASHES),
            "environment_fingerprint": asdict(self.environment_fingerprint)
            | {"sha256": self.environment_fingerprint.sha256},
            "criterion_identity": self.criterion_identity,
        }

    def __post_init__(self) -> None:
        if not _sha(self.execution_commit, 40):
            raise ValueError("full execution commit required")
        if not isinstance(self.environment_fingerprint, EnvironmentFingerprint):
            raise TypeError("environment fingerprint required")
        if (
            self.protocol_commit != PROTOCOL_COMMIT
            or self.instrumentation_commit != INSTRUMENTATION_COMMIT
            or self.result_schema_version != SCHEMA_VERSION
            or self.diagnostic_schema_version != DIAGNOSTIC_SCHEMA_VERSION
            or self.parent_experiment_id != PARENT_EXPERIMENT_ID
            or self.parent_protocol_commit != PARENT_PROTOCOL_COMMIT
            or self.parent_config_hash != PARENT_CONFIG_HASH
            or self.criterion_identity != CRITERION_IDENTITY
            or self.experiment_id != identity_for(self.payload())
        ):
            raise ValueError("Layer B descriptor identity mismatch")


def identity_for(payload: dict[str, Any]) -> str:
    required = {
        "execution_commit", "protocol_commit", "instrumentation_commit",
        "result_schema_version", "diagnostic_schema_version", "parent_experiment_id",
        "parent_protocol_commit", "parent_config_hash", "parent_artifact_sha256",
        "environment_fingerprint", "criterion_identity",
    }
    if (
        type(payload) is not dict or set(payload) != required
        or any(not item for item in payload.values())
    ):
        raise ValueError("Layer B identity payload incomplete")
    return "phase3-layer-b-" + hashlib.sha256(canonical_bytes(payload)).hexdigest()[:16]


def build_descriptor(
    *, execution_commit: str, environment_fingerprint: EnvironmentFingerprint,
) -> LayerBExecutionDescriptor:
    data = {
        "execution_commit": execution_commit,
        "protocol_commit": PROTOCOL_COMMIT,
        "instrumentation_commit": INSTRUMENTATION_COMMIT,
        "result_schema_version": SCHEMA_VERSION,
        "diagnostic_schema_version": DIAGNOSTIC_SCHEMA_VERSION,
        "parent_experiment_id": PARENT_EXPERIMENT_ID,
        "parent_protocol_commit": PARENT_PROTOCOL_COMMIT,
        "parent_config_hash": PARENT_CONFIG_HASH,
        "parent_artifact_sha256": dict(PARENT_HASHES),
        "environment_fingerprint": asdict(environment_fingerprint)
        | {"sha256": environment_fingerprint.sha256},
        "criterion_identity": CRITERION_IDENTITY,
    }
    return LayerBExecutionDescriptor(
        experiment_id=identity_for(data), execution_commit=execution_commit,
        environment_fingerprint=environment_fingerprint,
    )
