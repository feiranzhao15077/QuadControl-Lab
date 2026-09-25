"""Formal orchestration tests use synthetic records and never step a plant."""

from __future__ import annotations

import json
from dataclasses import replace
from pathlib import Path
from typing import Any, cast

import pytest

from core.contracts import ObservationSource
from core.params import QuadParams, SimulationParams
from experiments.simulation import formal_run_preflight as preflight_module
from experiments.simulation import paired_run_descriptor as descriptor_module
from experiments.simulation.baseline import BaselineScenario
from experiments.simulation.estimated_attitude_loop import EstimatedAttitudeLoopExperiment
from experiments.simulation.formal_result_writer import FormalResultWriter
from experiments.simulation.formal_run_preflight import FormalRunPreflightError
from experiments.simulation.paired_configuration import (
    PairedExperimentConfig,
    build_paired_experiments,
)
from experiments.simulation.paired_logging import (
    PairedAudit,
    PairedFailureEvent,
    PairedLog,
)
from experiments.simulation.paired_run_descriptor import build_pair_descriptors
from experiments.simulation.paired_runner import (
    PairedRunFailure,
    PairedRunner,
    PairedRunResult,
)

pytestmark = pytest.mark.unit


def _pair(params: QuadParams, simulation_params: SimulationParams) -> PairedRunner:
    config = PairedExperimentConfig(params, simulation_params, BaselineScenario.HOVER)
    ideal, estimated = build_paired_experiments(config)
    left, right = build_pair_descriptors(ideal, estimated)
    return PairedRunner(
        ideal=ideal, estimated=estimated,
        ideal_descriptor=left, estimated_descriptor=right,
    )


def _no_run(*_args: object, **_kwargs: object) -> PairedRunResult:
    raise AssertionError("formal preflight must stop before plant execution")


def test_dirty_tree_fails_formal_entry_before_run(
    params: QuadParams, simulation_params: SimulationParams,
    monkeypatch: pytest.MonkeyPatch, tmp_path: Path,
) -> None:
    pair = _pair(params, simulation_params)
    monkeypatch.setattr(pair, "run", _no_run)
    with pytest.raises(FormalRunPreflightError, match="clean Git worktree"):
        pair.run_formal(output_root=tmp_path)
    manifest = json.loads((next(tmp_path.iterdir()) / "manifest.json").read_text())
    assert manifest["status"] == "FAILED"
    assert manifest["audit"]["failure_phase"] == "formal_preflight"


def test_missing_tracked_source_fails_formal_entry_before_run(
    params: QuadParams, simulation_params: SimulationParams,
    monkeypatch: pytest.MonkeyPatch, tmp_path: Path,
) -> None:
    pair = _pair(params, simulation_params)
    pair._ideal_descriptor = replace(pair._ideal_descriptor, worktree_dirty=False)
    pair._estimated_descriptor = replace(pair._estimated_descriptor, worktree_dirty=False)
    revision = pair._ideal_descriptor.code_revision
    source_hash = pair._ideal_descriptor.code_tree_sha256
    monkeypatch.setattr(
        descriptor_module, "_code_provenance", lambda: (revision, source_hash, False)
    )
    monkeypatch.setattr(
        preflight_module, "_sources_absent_from_git",
        lambda: ("experiments/simulation/missing.py",),
    )
    monkeypatch.setattr(pair, "run", _no_run)
    with pytest.raises(FormalRunPreflightError, match="absent from the Git snapshot"):
        pair.run_formal(output_root=tmp_path)


def test_bypassed_formal_preflight_cannot_run_plant(
    params: QuadParams, simulation_params: SimulationParams,
    monkeypatch: pytest.MonkeyPatch, tmp_path: Path,
) -> None:
    pair = _pair(params, simulation_params)
    monkeypatch.setattr(pair, "preflight_formal", lambda: None)
    monkeypatch.setattr(pair, "run", _no_run)
    with pytest.raises(FormalRunPreflightError, match="not armed"):
        pair.run_formal(output_root=tmp_path)


def test_formal_armed_pair_rejects_ordinary_run(
    params: QuadParams, simulation_params: SimulationParams,
) -> None:
    pair = _pair(params, simulation_params)
    estimated = cast(EstimatedAttitudeLoopExperiment, pair._estimated.runner)
    estimated.arm_formal_preflight()
    with pytest.raises(ValueError, match="must use run_formal"):
        pair.run()
    assert not pair._has_run


class _SpyWriter:
    def __init__(self, destination: Path) -> None:
        self.destination = destination
        self.calls: list[tuple[str, Any]] = []

    def record_arm_success(self, **kwargs: Any) -> None:
        self.calls.append(("success", kwargs))

    def record_arm_failure(self, **kwargs: Any) -> Path:
        self.calls.append(("failure", kwargs))
        return self.destination

    def record_preflight_failure(self, **kwargs: Any) -> Path:
        self.calls.append(("preflight_failure", kwargs))
        return self.destination

    def finalize_pair(self) -> Path:
        self.calls.append(("finalize", None))
        return self.destination


def _arm_and_spy(
    pair: PairedRunner, monkeypatch: pytest.MonkeyPatch, tmp_path: Path,
) -> _SpyWriter:
    estimated = cast(EstimatedAttitudeLoopExperiment, pair._estimated.runner)
    monkeypatch.setattr(pair, "preflight_formal", estimated.arm_formal_preflight)
    spy = _SpyWriter(tmp_path / "synthetic-pair")
    monkeypatch.setattr(FormalResultWriter, "begin_pair", lambda **_kwargs: spy)
    return spy


def test_formal_success_sends_both_logs_to_writer(
    params: QuadParams, simulation_params: SimulationParams,
    monkeypatch: pytest.MonkeyPatch, tmp_path: Path,
) -> None:
    pair = _pair(params, simulation_params)
    spy = _arm_and_spy(pair, monkeypatch, tmp_path)
    ideal_log = cast(PairedLog, object())
    estimated_log = cast(PairedLog, object())
    result = PairedRunResult(
        ideal_log, estimated_log, pair._ideal_descriptor, pair._estimated_descriptor,
    )
    monkeypatch.setattr(pair, "run", lambda: result)
    assert pair.run_formal(output_root=tmp_path) == spy.destination
    assert [call[0] for call in spy.calls] == ["success", "success", "finalize"]
    assert spy.calls[0][1]["source"] is ObservationSource.IDEAL_BENCHMARK
    assert spy.calls[1][1]["source"] is ObservationSource.ESTIMATED


def test_formal_failure_sends_audit_to_writer_without_fallback(
    params: QuadParams, simulation_params: SimulationParams,
    monkeypatch: pytest.MonkeyPatch, tmp_path: Path,
) -> None:
    pair = _pair(params, simulation_params)
    spy = _arm_and_spy(pair, monkeypatch, tmp_path)
    audit = PairedAudit(
        rejected_observation_count=1,
        failure_reason="EstimatedObservationRejected: stale sample",
        failure_event=PairedFailureEvent(
            ObservationSource.ESTIMATED, "control", 3, 0.003, 2,
            ObservationSource.ESTIMATED,
        ),
    )
    failure = PairedRunFailure(
        "paired run failed", audit=audit, completed_ideal=cast(PairedLog, object()),
    )

    def fail_run() -> PairedRunResult:
        raise failure

    monkeypatch.setattr(pair, "run", fail_run)
    with pytest.raises(PairedRunFailure):
        pair.run_formal(output_root=tmp_path)
    assert [call[0] for call in spy.calls] == ["success", "failure"]
    record = spy.calls[1][1]["record"]
    assert record.descriptor.observation_source is ObservationSource.ESTIMATED
    assert record.audit.fallback_count == 0
    assert record.audit.failure_event.step_index == 3


def test_log_validation_failure_is_persisted_as_failed_arm(
    params: QuadParams, simulation_params: SimulationParams,
    monkeypatch: pytest.MonkeyPatch, tmp_path: Path,
) -> None:
    pair = _pair(params, simulation_params)
    spy = _arm_and_spy(pair, monkeypatch, tmp_path)
    result = PairedRunResult(
        cast(PairedLog, object()), cast(PairedLog, object()),
        pair._ideal_descriptor, pair._estimated_descriptor,
    )
    monkeypatch.setattr(pair, "run", lambda: result)

    def reject_log(**kwargs: Any) -> None:
        spy.calls.append(("success", kwargs))
        raise ValueError("synthetic schema failure")

    monkeypatch.setattr(spy, "record_arm_success", reject_log)
    with pytest.raises(ValueError, match="synthetic schema failure"):
        pair.run_formal(output_root=tmp_path)
    assert [call[0] for call in spy.calls] == ["success", "failure"]
    record = spy.calls[1][1]["record"]
    assert record.audit.failure_event.stage == "result_logging"
    assert record.audit.failure_reason == "ValueError: synthetic schema failure"
