"""Release candidate audit contracts; no plant or paired runner is executed."""

from __future__ import annotations

from pathlib import Path
from types import SimpleNamespace
from typing import cast

import pytest

from core.params import QuadParams, SimulationParams
from experiments.simulation import formal_run_preflight as preflight_module
from experiments.simulation.baseline import BaselineScenario
from experiments.simulation.environment_fingerprint import capture_environment_fingerprint
from experiments.simulation.formal_run_preflight import FormalRunPreflight, FormalRunPreflightError
from experiments.simulation.paired_configuration import (
    PairedExperimentArm,
    PairedExperimentConfig,
    build_paired_experiments,
)
from experiments.simulation.paired_run_descriptor import (
    PairRunDescriptor,
    build_pair_descriptors,
)
from experiments.simulation.paired_runner import PairedRunner

pytestmark = pytest.mark.unit
_REPOSITORY = Path(__file__).resolve().parents[2]


def test_missing_tracked_source_rejected(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    tracked = tmp_path / "core/tracked.py"
    missing = tmp_path / "experiments/simulation/untracked.py"
    tracked.parent.mkdir(parents=True)
    missing.parent.mkdir(parents=True)
    tracked.write_text("", encoding="utf-8")
    missing.write_text("", encoding="utf-8")
    monkeypatch.setattr(preflight_module, "_REPOSITORY", tmp_path)
    monkeypatch.setattr(
        preflight_module.subprocess, "run",
        lambda *_args, **_kwargs: SimpleNamespace(stdout=b"core/tracked.py\0"),
    )
    assert preflight_module._sources_absent_from_git() == (
        "experiments/simulation/untracked.py",
    )
    clean = cast(PairRunDescriptor, SimpleNamespace(worktree_dirty=False))
    arm = cast(PairedExperimentArm, object())
    with pytest.raises(FormalRunPreflightError, match="absent from the Git snapshot"):
        FormalRunPreflight.validate(arm, arm, clean, clean)


def test_environment_fingerprint_available() -> None:
    fingerprint = capture_environment_fingerprint()
    assert fingerprint.python_version
    assert fingerprint.platform
    versions = dict(fingerprint.dependencies)
    assert versions["numpy"]
    assert versions["PyYAML"]
    assert "scipy" in versions
    assert len(fingerprint.sha256) == 64


def test_release_protocol_files_exist() -> None:
    documents = (
        "phase3_formal_paired_experiment_protocol.md",
        "phase3_result_persistence_protocol.md",
        "phase3_release_candidate_checklist.md",
    )
    for name in documents:
        path = _REPOSITORY / "docs/experiments" / name
        assert path.is_file()
        assert path.read_text(encoding="utf-8").startswith("# Phase 3")


def test_formal_preflight_chain_callable_without_running(
    params: QuadParams,
    simulation_params: SimulationParams,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    config = PairedExperimentConfig(params, simulation_params, BaselineScenario.HOVER)
    ideal, estimated = build_paired_experiments(config)
    ideal_descriptor, estimated_descriptor = build_pair_descriptors(ideal, estimated)
    paired_runner = PairedRunner(
        ideal=ideal,
        estimated=estimated,
        ideal_descriptor=ideal_descriptor,
        estimated_descriptor=estimated_descriptor,
    )
    calls: list[tuple[object, ...]] = []
    monkeypatch.setattr(
        FormalRunPreflight, "validate",
        lambda *args: calls.append(args),
    )
    paired_runner.preflight_formal()
    assert calls == [(ideal, estimated, ideal_descriptor, estimated_descriptor)]
    assert not paired_runner._has_run
    assert ideal.controller.step_count == estimated.controller.step_count == 0
