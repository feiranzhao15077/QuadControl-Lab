"""Single gated Layer A formal entry. Dry preflight never runs either harness."""

from __future__ import annotations

import subprocess
from dataclasses import dataclass
from pathlib import Path

from experiments.simulation.environment_fingerprint import capture_environment_fingerprint
from experiments.simulation.layer_a_controlled_input import (
    LAYER_A1_GRAVITY_CONSISTENT,
    LAYER_A2_BODY_Z_DIRECTION,
    aggregate_formula_audits,
    audit_update_formula,
    run_layer_a_case,
)
from experiments.simulation.layer_a_execution_identity import (
    FormalLayerAExecutionDescriptor,
    build_layer_a_execution_descriptor,
)
from experiments.simulation.layer_a_result_assembler import assemble_layer_a_result
from experiments.simulation.layer_a_result_schema import validate_layer_a_result
from experiments.simulation.layer_a_result_writer import LayerAResultWriter


@dataclass(frozen=True, slots=True)
class LayerAFormalPreflight:
    descriptor: FormalLayerAExecutionDescriptor
    destination: Path
    a1_execution_count: int = 0
    a2_execution_count: int = 0


def _source_identity(source_root: Path) -> tuple[str, str]:
    def git(*args: str) -> str:
        completed = subprocess.run(
            ["git", "-C", str(source_root), *args],
            check=True, capture_output=True, text=True, encoding="utf-8",
        )
        return completed.stdout.strip()

    return git("rev-parse", "HEAD"), git("status", "--porcelain", "--untracked-files=all")


def preflight_formal_layer_a(
    *, expected_head: str, expected_environment_sha256: str,
    output_root: Path, expected_experiment_id: str | None = None,
) -> LayerAFormalPreflight:
    """Read-only checks of source, environment, identity, and destination."""
    source_root = Path(__file__).resolve().parents[2]
    head, status = _source_identity(source_root)
    if head != expected_head or status:
        raise ValueError("formal Layer A requires expected clean source commit")
    environment = capture_environment_fingerprint()
    if environment.sha256 != expected_environment_sha256:
        raise ValueError("formal Layer A environment fingerprint mismatch")
    descriptor = build_layer_a_execution_descriptor(
        execution_commit=head, environment_fingerprint=environment,
    )
    if expected_experiment_id is not None and descriptor.experiment_id != expected_experiment_id:
        raise ValueError("formal Layer A experiment identity mismatch")
    # Resolve writer and frozen contracts without starting an estimator or writing a file.
    if not all(callable(item) for item in (
        run_layer_a_case, audit_update_formula, aggregate_formula_audits,
        assemble_layer_a_result, validate_layer_a_result,
    )):
        raise RuntimeError("formal Layer A execution contract is unavailable")
    LayerAResultWriter(output_root)
    destination = Path(output_root).resolve() / descriptor.experiment_id
    if destination.exists():
        raise FileExistsError(f"formal Layer A destination already exists: {destination}")
    return LayerAFormalPreflight(descriptor=descriptor, destination=destination)


def run_formal_layer_a(
    *, expected_head: str, expected_environment_sha256: str,
    output_root: Path, expected_experiment_id: str | None = None,
    dry_run: bool = True,
) -> LayerAFormalPreflight | Path:
    """Dry by default. A full call validates both cases before atomic publication."""
    gate = preflight_formal_layer_a(
        expected_head=expected_head,
        expected_environment_sha256=expected_environment_sha256,
        output_root=output_root,
        expected_experiment_id=expected_experiment_id,
    )
    if dry_run:
        return gate
    a1 = run_layer_a_case(LAYER_A1_GRAVITY_CONSISTENT)
    a2 = run_layer_a_case(LAYER_A2_BODY_Z_DIRECTION)
    record = assemble_layer_a_result(gate.descriptor, a1, a2)
    validate_layer_a_result(record)
    return LayerAResultWriter(output_root).publish(record)
