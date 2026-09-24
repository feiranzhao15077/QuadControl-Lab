"""Strict, read-only source gate reserved for future formal paired runs."""

from __future__ import annotations

import subprocess
from pathlib import Path

from experiments.simulation.estimated_attitude_loop import EstimatedAttitudeLoopExperiment
from experiments.simulation.paired_configuration import PairedExperimentArm
from experiments.simulation.paired_run_descriptor import (
    PairRunDescriptor,
    assert_descriptor_pair,
)

__all__ = ["FormalRunPreflight", "FormalRunPreflightError"]

_REPOSITORY = Path(__file__).resolve().parents[2]
_RUNTIME_PACKAGES = ("core", "controllers", "simulation", "estimation", "experiments")


class FormalRunPreflightError(ValueError):
    """A formal run lacks reconstructible source provenance."""


def _sources_absent_from_git() -> tuple[str, ...]:
    """Find runtime Python files that HEAD cannot reconstruct, including ignored files."""
    try:
        output = subprocess.run(
            ["git", "ls-files", "-z", "--", *_RUNTIME_PACKAGES],
            cwd=_REPOSITORY,
            check=True,
            capture_output=True,
        ).stdout
    except (OSError, subprocess.CalledProcessError) as error:
        raise FormalRunPreflightError("cannot inspect tracked runtime sources") from error
    tracked = {item.decode("utf-8").replace("\\", "/") for item in output.split(b"\0") if item}
    actual = {
        path.relative_to(_REPOSITORY).as_posix()
        for package in _RUNTIME_PACKAGES
        for path in (_REPOSITORY / package).rglob("*.py")
        if "__pycache__" not in path.parts
    }
    return tuple(sorted(actual - tracked))


class FormalRunPreflight:
    """Verify a clean, reconstructible pair without starting either runner."""

    @staticmethod
    def validate(
        ideal: PairedExperimentArm,
        estimated: PairedExperimentArm,
        ideal_descriptor: PairRunDescriptor,
        estimated_descriptor: PairRunDescriptor,
    ) -> None:
        if ideal_descriptor.worktree_dirty or estimated_descriptor.worktree_dirty:
            raise FormalRunPreflightError("formal run requires a clean Git worktree")
        missing = _sources_absent_from_git()
        if missing:
            raise FormalRunPreflightError(
                "runtime source is absent from the Git snapshot: " + ", ".join(missing)
            )
        try:
            assert_descriptor_pair(ideal, estimated, ideal_descriptor, estimated_descriptor)
        except ValueError as error:
            raise FormalRunPreflightError("formal pair descriptor mismatch") from error
        if not isinstance(estimated.runner, EstimatedAttitudeLoopExperiment):
            raise FormalRunPreflightError("formal estimated arm has the wrong runner")
        try:
            estimated.runner.arm_formal_preflight()
        except ValueError as error:
            raise FormalRunPreflightError(
                "formal estimator initialization preflight failed"
            ) from error
