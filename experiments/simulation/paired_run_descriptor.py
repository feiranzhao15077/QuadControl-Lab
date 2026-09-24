"""Immutable, source-specific descriptors for one matched experiment pair."""

from __future__ import annotations

import hashlib
import json
import subprocess
from dataclasses import dataclass, fields, is_dataclass, replace
from enum import Enum
from math import isfinite
from pathlib import Path
from typing import Any

import numpy as np

from core.contracts import ObservationSource
from experiments.simulation.environment_fingerprint import (
    EnvironmentFingerprint,
    capture_environment_fingerprint,
)
from experiments.simulation.paired_configuration import (
    PairedExperimentArm,
    assert_pair_parity,
)

__all__ = [
    "PairRunDescriptor",
    "assert_code_provenance",
    "assert_descriptor_pair",
    "build_pair_descriptors",
]

_REPOSITORY = Path(__file__).resolve().parents[2]
_RUNTIME_PACKAGES = ("core", "controllers", "simulation", "estimation", "experiments")


def _code_provenance() -> tuple[str, str, bool]:
    """Identify HEAD and the exact Python source tree, including untracked files."""
    try:
        revision = subprocess.run(
            ["git", "rev-parse", "HEAD"], cwd=_REPOSITORY, check=True,
            capture_output=True, text=True,
        ).stdout.strip()
        dirty = bool(subprocess.run(
            ["git", "status", "--porcelain", "--untracked-files=all"],
            cwd=_REPOSITORY, check=True, capture_output=True, text=True,
        ).stdout)
    except (OSError, subprocess.CalledProcessError) as error:
        raise ValueError("paired run requires a readable Git working tree") from error
    digest = hashlib.sha256()
    sources = sorted(
        path
        for package in _RUNTIME_PACKAGES
        for path in (_REPOSITORY / package).rglob("*.py")
        if "__pycache__" not in path.parts
    )
    if not sources:
        raise ValueError("paired run has no runtime Python sources to fingerprint")
    for path in sources:
        relative = path.relative_to(_REPOSITORY).as_posix().encode("utf-8")
        content = path.read_bytes()
        digest.update(len(relative).to_bytes(8, "big"))
        digest.update(relative)
        digest.update(len(content).to_bytes(8, "big"))
        digest.update(content)
    return revision, digest.hexdigest(), dirty


def _canonical(value: Any) -> Any:
    if isinstance(value, Enum):
        return value.value
    if isinstance(value, Path):
        return value.as_posix()
    if isinstance(value, np.ndarray):
        return [_canonical(item) for item in value.tolist()]
    if is_dataclass(value) and not isinstance(value, type):
        return {item.name: _canonical(getattr(value, item.name)) for item in fields(value)}
    if isinstance(value, (tuple, list)):
        return [_canonical(item) for item in value]
    if isinstance(value, dict):
        return {str(key): _canonical(item) for key, item in value.items()}
    if isinstance(value, (str, int, float, bool)) or value is None:
        return value
    raise TypeError(f"unsupported descriptor value: {type(value).__name__}")


def _digest(value: Any) -> str:
    payload = json.dumps(
        _canonical(value), sort_keys=True, separators=(",", ":"), allow_nan=False
    ).encode("utf-8")
    return hashlib.sha256(payload).hexdigest()


@dataclass(frozen=True, slots=True)
class PairRunDescriptor:
    """Run identity and fixed-input fingerprints; construction never runs a plant."""

    experiment_id: str
    configuration_hash: str
    plant_hash: str
    controller_hash: str
    actuator_hash: str
    initial_state_hash: str
    reference_hash: str
    quad_params_sha256: str
    simulation_params_sha256: str
    code_revision: str
    code_tree_sha256: str
    worktree_dirty: bool
    environment_fingerprint: EnvironmentFingerprint
    seed: int
    dt_physics_s: float
    dt_control_s: float
    dt_sensor_s: float
    horizon_s: float
    observation_source: ObservationSource

    def __post_init__(self) -> None:
        if not self.experiment_id or not self.code_revision.strip():
            raise ValueError("experiment ID and code revision are required")
        for name in (
            "configuration_hash",
            "plant_hash",
            "controller_hash",
            "actuator_hash",
            "initial_state_hash",
            "reference_hash",
            "quad_params_sha256",
            "simulation_params_sha256",
            "code_tree_sha256",
        ):
            value = getattr(self, name)
            if not isinstance(value, str) or len(value) != 64:
                raise ValueError(f"{name} must be a SHA-256 hex digest")
            try:
                bytes.fromhex(value)
            except ValueError as error:
                raise ValueError(f"{name} must be a SHA-256 hex digest") from error
        if type(self.seed) is not int:
            raise TypeError("seed must be an int")
        if type(self.worktree_dirty) is not bool:
            raise TypeError("worktree_dirty must be a bool")
        if not isinstance(self.environment_fingerprint, EnvironmentFingerprint):
            raise TypeError("environment_fingerprint must be an EnvironmentFingerprint")
        for name in ("dt_physics_s", "dt_control_s", "dt_sensor_s", "horizon_s"):
            value = getattr(self, name)
            if not isfinite(value) or value <= 0.0:
                raise ValueError(f"{name} must be finite and positive")
        if not isinstance(self.observation_source, ObservationSource):
            raise TypeError("observation_source must be ObservationSource")


def build_pair_descriptors(
    ideal: PairedExperimentArm,
    estimated: PairedExperimentArm,
    *,
    code_revision: str | None = None,
) -> tuple[PairRunDescriptor, PairRunDescriptor]:
    """Hash the single shared configuration and label only the source differently."""
    assert_pair_parity(ideal, estimated)
    actual_revision, code_tree_sha256, worktree_dirty = _code_provenance()
    environment_fingerprint = capture_environment_fingerprint()
    if code_revision is not None and code_revision != actual_revision:
        raise ValueError("code revision does not match the current Git HEAD")
    config = ideal.config
    params = config.params
    spec = ideal.spec
    plant_hash = _digest(
        (params.body, params.frame, params.motor, params.mixer, params.environment)
    )
    controller_hash = _digest(
        (params.control.attitude, params.control.rate, params.body.inertia_kgm2, spec.dt_control_s)
    )
    actuator_hash = _digest(
        (
            params.motor,
            params.mixer,
            ideal.plant.rotor_state.rotor_speed_squared_radps2,
            ideal.plant._rotor_model.tau_m_s,
            "V1ActuatorPolicy",
        )
    )
    initial_state_hash = _digest(ideal.initial_state.as_vector())
    reference_hash = _digest(ideal.reference)
    simulation_params_sha256 = _digest(config.simulation_params)
    quad_params_sha256 = params.provenance.source_sha256
    configuration_hash = _digest(
        (
            plant_hash,
            controller_hash,
            actuator_hash,
            initial_state_hash,
            reference_hash,
            simulation_params_sha256,
            quad_params_sha256,
            config.scenario,
            spec,
            ideal.seed,
        )
    )
    ideal_descriptor = PairRunDescriptor(
        experiment_id=f"phase3-paired-{config.scenario.value}-{configuration_hash[:12]}",
        configuration_hash=configuration_hash,
        plant_hash=plant_hash,
        controller_hash=controller_hash,
        actuator_hash=actuator_hash,
        initial_state_hash=initial_state_hash,
        reference_hash=reference_hash,
        quad_params_sha256=quad_params_sha256,
        simulation_params_sha256=simulation_params_sha256,
        code_revision=actual_revision,
        code_tree_sha256=code_tree_sha256,
        worktree_dirty=worktree_dirty,
        environment_fingerprint=environment_fingerprint,
        seed=ideal.seed,
        dt_physics_s=spec.dt_physics_s,
        dt_control_s=spec.dt_control_s,
        dt_sensor_s=spec.dt_sensor_s,
        horizon_s=spec.duration_s,
        observation_source=ObservationSource.IDEAL_BENCHMARK,
    )
    return ideal_descriptor, replace(
        ideal_descriptor, observation_source=ObservationSource.ESTIMATED
    )


def assert_descriptor_pair(
    ideal: PairedExperimentArm,
    estimated: PairedExperimentArm,
    ideal_descriptor: PairRunDescriptor,
    estimated_descriptor: PairRunDescriptor,
) -> None:
    """Reject tampered descriptors or changed assemblies immediately before execution."""
    if ideal_descriptor.code_revision != estimated_descriptor.code_revision:
        raise ValueError("paired code revisions differ")
    expected = build_pair_descriptors(
        ideal, estimated, code_revision=ideal_descriptor.code_revision
    )
    if (ideal_descriptor, estimated_descriptor) != expected:
        raise ValueError("paired descriptors differ from the locked configuration")


def assert_code_provenance(descriptor: PairRunDescriptor) -> None:
    """Detect source or environment changes between the two arm executions."""
    revision, source_hash, dirty = _code_provenance()
    if (
        descriptor.code_revision != revision
        or descriptor.code_tree_sha256 != source_hash
        or descriptor.worktree_dirty != dirty
        or descriptor.environment_fingerprint != capture_environment_fingerprint()
    ):
        raise ValueError("paired execution provenance changed during execution")
