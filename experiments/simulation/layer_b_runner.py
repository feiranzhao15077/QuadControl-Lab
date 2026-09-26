"""One formal Layer B entry; dry mode never advances the plant."""

from __future__ import annotations

import subprocess
from dataclasses import asdict, dataclass
from pathlib import Path

from core.contracts import ObservationSource
from experiments.simulation.baseline import BaselineScenario
from experiments.simulation.environment_fingerprint import capture_environment_fingerprint
from experiments.simulation.estimated_attitude_loop import EstimatedAttitudeLoopExperiment
from experiments.simulation.formal_result_writer import (
    FormalResultWriter,
    _audit_payload,
    _json_value,
    _step_rows,
    _validate_initialization,
)
from experiments.simulation.formal_run_preflight import (
    FormalRunPreflight,
    _sources_absent_from_git,
)
from experiments.simulation.layer_b_assembler import assemble_layer_b_result
from experiments.simulation.layer_b_diagnostic import collect_diagnostic_events
from experiments.simulation.layer_b_equivalence import LayerBReplayEquivalenceChecker
from experiments.simulation.layer_b_identity import (
    PARENT_CONFIG_HASH,
    PARENT_ENVIRONMENT,
    LayerBExecutionDescriptor,
    build_descriptor,
    verify_parent_artifacts,
)
from experiments.simulation.layer_b_schema import validate_layer_b_result
from experiments.simulation.layer_b_writer import LayerBResultWriter
from experiments.simulation.paired_configuration import (
    PairedExperimentArm,
    build_paired_experiments,
    load_paired_config,
)
from experiments.simulation.paired_logging import adapt_estimated_log
from experiments.simulation.paired_run_descriptor import (
    PairRunDescriptor,
    assert_code_provenance,
    build_pair_descriptors,
)


@dataclass(frozen=True, slots=True)
class LayerBFormalGate:
    descriptor: LayerBExecutionDescriptor
    parent_directory: Path
    destination: Path
    estimated_arm: PairedExperimentArm
    estimated_descriptor: PairRunDescriptor
    simulation_execution_count: int = 0


def _source_identity() -> tuple[str, bool]:
    root = Path(__file__).resolve().parents[2]
    def git(*args: str) -> str:
        return subprocess.run(
            ["git", "-C", str(root), *args], check=True,
            capture_output=True, text=True, encoding="utf-8",
        ).stdout.strip()
    return git("rev-parse", "HEAD"), bool(git("status", "--porcelain", "--untracked-files=all"))


def preflight_formal_layer_b(
    *, expected_head: str, expected_environment_sha256: str,
    parent_directory: Path, output_root: Path,
    expected_experiment_id: str | None = None,
) -> LayerBFormalGate:
    """Read-only formal checks and fresh assembly, with zero physics steps."""
    head, dirty = _source_identity()
    if head != expected_head or dirty:
        raise ValueError("Layer B requires expected clean source commit")
    if _sources_absent_from_git():
        raise ValueError("Layer B runtime source is absent from Git snapshot")
    environment = capture_environment_fingerprint()
    if environment.sha256 != expected_environment_sha256:
        raise ValueError("Layer B environment fingerprint mismatch")
    if asdict(environment) != {
        "python_version": PARENT_ENVIRONMENT["python_version"],
        "platform": PARENT_ENVIRONMENT["platform"],
        "dependencies": tuple(tuple(item) for item in PARENT_ENVIRONMENT["dependencies"]),
    }:
        raise ValueError("Layer B environment differs from parent")
    verify_parent_artifacts(parent_directory)
    descriptor = build_descriptor(execution_commit=head, environment_fingerprint=environment)
    if expected_experiment_id is not None and descriptor.experiment_id != expected_experiment_id:
        raise ValueError("Layer B deterministic identity mismatch")
    root = Path(__file__).resolve().parents[2]
    config = load_paired_config(
        scenario=BaselineScenario.ATTITUDE_STEP,
        quad_params_path=root / "configs/quad_params.yaml",
        simulation_params_path=root / "configs/simulation_params.yaml",
    )
    ideal, estimated = build_paired_experiments(config, estimated_diagnostics_enabled=True)
    ideal_descriptor, estimated_descriptor = build_pair_descriptors(
        ideal, estimated, code_revision=head,
    )
    if (
        estimated_descriptor.configuration_hash != PARENT_CONFIG_HASH
        or estimated_descriptor.experiment_id != descriptor.parent_experiment_id
        or estimated_descriptor.seed != 0
        or estimated_descriptor.horizon_s != 10.0
        or estimated_descriptor.dt_physics_s != 0.001
        or estimated_descriptor.dt_control_s != 0.01
        or estimated_descriptor.dt_sensor_s != 0.01
        or estimated_descriptor.observation_source is not ObservationSource.ESTIMATED
    ):
        raise ValueError("Layer B assembled configuration differs from parent")
    FormalRunPreflight.validate(ideal, estimated, ideal_descriptor, estimated_descriptor)
    if not isinstance(estimated.runner, EstimatedAttitudeLoopExperiment):
        raise TypeError("ESTIMATED runner unavailable")
    LayerBResultWriter(output_root)
    destination = Path(output_root).resolve() / descriptor.experiment_id
    if destination.exists():
        raise FileExistsError("Layer B result destination already exists")
    if not all(callable(item) for item in (
        LayerBReplayEquivalenceChecker.check_path, assemble_layer_b_result,
        validate_layer_b_result, LayerBResultWriter.publish,
    )):
        raise RuntimeError("Layer B execution contract unavailable")
    return LayerBFormalGate(
        descriptor=descriptor, parent_directory=Path(parent_directory).resolve(),
        destination=destination, estimated_arm=estimated,
        estimated_descriptor=estimated_descriptor,
    )


def run_formal_layer_b(
    *, expected_head: str, expected_environment_sha256: str,
    parent_directory: Path, output_root: Path,
    expected_experiment_id: str | None = None, dry_run: bool = True,
) -> LayerBFormalGate | Path:
    gate = preflight_formal_layer_b(
        expected_head=expected_head,
        expected_environment_sha256=expected_environment_sha256,
        parent_directory=parent_directory, output_root=output_root,
        expected_experiment_id=expected_experiment_id,
    )
    if dry_run:
        return gate
    arm = gate.estimated_arm
    runner = arm.runner
    assert isinstance(runner, EstimatedAttitudeLoopExperiment)
    descriptor = gate.estimated_descriptor
    raw = runner.run(
        spec=arm.spec, initial_state=arm.initial_state,
        quad_params_sha256=descriptor.quad_params_sha256,
        simulation_params_sha256=descriptor.simulation_params_sha256,
        git_commit=descriptor.code_revision,
    )
    log = adapt_estimated_log(raw, descriptor=descriptor)
    assert_code_provenance(descriptor)
    shared = _json_value(FormalResultWriter._arm_record(
        descriptor, _audit_payload(status="SUCCEEDED", audit=log.audit),
        _step_rows(log, descriptor),
        _validate_initialization(runner.initialization_provenance),
    ))
    equivalence = LayerBReplayEquivalenceChecker.check_path(gate.parent_directory, shared)
    events = collect_diagnostic_events(raw)
    snapshots = tuple(item.snapshot for item in raw.diagnostic_events)
    record = assemble_layer_b_result(
        descriptor=gate.descriptor, replay_shared_record=shared, events=events,
        snapshots=snapshots, equivalence=equivalence,
    )
    validate_layer_b_result(record)
    return LayerBResultWriter(output_root).publish(record)
