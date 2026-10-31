"""Flight composition, explicit terminal failures and no fabricated initial pose."""

import argparse
import json
import queue
from types import SimpleNamespace

import pytest

from visualization import live_autonomy as live
from visualization.__main__ import ResetRun, ViewerSession
from visualization.protocol import PoseSample


def sample(index):
    return PoseSample(
        index, index * .001, (0, 0, .12), (0, 0, 0), (1, 0, 0, 0), (0, 0, 0),
        "ESTIMATED", scenario_id="forest_l2_medium", mission_state="READY",
        reference_enu_m=(0, 0, .12),
    )


def fake_config(monkeypatch):
    protocol = {"measurement_noise": {"seed": 123}, "mutable": []}
    monkeypatch.setattr(live, "configuration", lambda _: ({}, {}, protocol, {
        "id": "test", "start_m": [-5, 0, 2.5], "goal_m": [5, 0, 2.5]
    }))
    return protocol


def test_each_run_has_fresh_mission_and_forwards_committed_callback(monkeypatch, tmp_path):
    protocol = fake_config(monkeypatch)
    missions = []
    received = []

    def mission(config, _):
        assert config["mutable"] == []
        config["mutable"].append("changed only inside this run")
        instance = object()
        missions.append(instance)
        return instance

    def runner(case_id, **kwargs):
        assert case_id == "forest_l2_medium" and kwargs["estimated"] is True
        assert kwargs["mission"] is missions[-1]
        assert kwargs["measurement_noise"] == {"seed": 123}
        kwargs["on_sample"](sample(1))
        return {"status": "COMPLETED"}

    monkeypatch.setattr(live, "make_mission", mission)
    monkeypatch.setattr(live, "run_scenario", runner)
    flight = live.LiveAutonomyFlight("forest_l2_medium")
    for i in range(2):
        result = flight.run(on_sample=received.append, output_folder=tmp_path / str(i))
        assert result["status"] == "COMPLETED"
    assert len(received) == 2 and missions[0] is not missions[1]
    assert protocol["mutable"] == []


def test_formal_failure_is_retained_and_operator_interrupt_is_not_swallowed(monkeypatch, tmp_path):
    fake_config(monkeypatch)
    monkeypatch.setattr(live, "make_mission", lambda *_: object())
    path = tmp_path / "estimated-nav-test"
    path.mkdir()
    (path / "manifest.json").write_text(json.dumps({"status": "FAILED", "reason": "AID_STALE"}))

    def fail(*_, **__):
        raise RuntimeError("sensor failure")

    monkeypatch.setattr(live, "run_scenario", fail)
    flight = live.LiveAutonomyFlight("forest_l2_medium")
    result = flight.run(on_sample=lambda _: None, output_folder=tmp_path)
    assert result == {
        "status": "FAILED", "reason": "AID_STALE", "manifest": str(path / "manifest.json")
    }

    def reset(*_, **__):
        raise ResetRun("operator reset")

    monkeypatch.setattr(live, "run_scenario", reset)
    with pytest.raises(ResetRun):
        flight.run(on_sample=lambda _: None, output_folder=tmp_path)


@pytest.mark.parametrize(
    "status,committed", [("COMPLETED", True), ("FAILED", True), ("FAILED", False)]
)
def test_live_session_starts_with_real_commit_and_reports_actual_terminal_status(
    monkeypatch, tmp_path, status, committed
):
    frames = []
    server = SimpleNamespace(commands=queue.Queue(), publish=lambda frame: frames.append(frame))
    real_task_display = live.LiveAutonomyFlight.task_display

    class Flight:
        configuration_sha256 = "a" * 64

        def __init__(self, _):
            self.task = live.MissionTask(((5.0, 0.0, 2.5),))
            self.source_request_id = ""
            self.operator_task = self.mission = None

        task_display = real_task_display

        def run(self, *, on_sample, output_folder):
            assert frames == []  # No guessed plant pose before the real first commit.
            if committed:
                on_sample(sample(1))
            return {"status": status, "reason": "original refusal" if status == "FAILED" else ""}

    monkeypatch.setattr(live, "LiveAutonomyFlight", Flight)
    args = argparse.Namespace(
        source=None, live_mission="forest_l2_medium", autoplay=True,
        output_root=tmp_path, duration=10, attitude_step=False, once=True,
    )
    ViewerSession(args, server).run()
    if committed:
        assert frames[0]["state_index"] == 1 and frames[0]["sim_time_s"] == .001
    else:
        assert len(frames) == 1 and frames[0]["kind"] == "run_status"
        assert "position_enu_m" not in frames[0]
    assert all(f["mode"] == "LIVE_ESTIMATED_AUTONOMY" for f in frames)
    assert frames[-1]["playback_state"] == status
    assert frames[-1]["run_reason" if committed else "reason"] == (
        "original refusal" if status == "FAILED" else ""
    )
    manifest = json.loads(next(tmp_path.glob("*/manifest.json")).read_text())
    assert manifest["status"] == status and not manifest["benchmark_only"]
    assert manifest["position_missing"] is not committed and manifest["duration_s"] is None


@pytest.mark.parametrize("option", ["monitor_recompute", "attitude_step", "playback_rate"])
def test_live_mode_rejects_mixed_recompute_benchmark_or_speed(option, tmp_path):
    args = {"source": None, "live_mission": "forest_l2_medium", "autoplay": False,
            "output_root": tmp_path, "attitude_step": False, "playback_rate": 1}
    args[option] = 2 if option == "playback_rate" else True
    with pytest.raises(ValueError):
        ViewerSession(argparse.Namespace(**args), object())


def test_unknown_live_case_is_rejected():
    with pytest.raises(ValueError, match="Unsupported"):
        live.LiveAutonomyFlight("invented")


def test_screened_audit_is_explicit_and_changes_execution_identity(monkeypatch, tmp_path):
    fake_config(monkeypatch)
    instances = []

    def make_mission(config, _):
        mission = SimpleNamespace(world=SimpleNamespace(boxes=()), audit="legacy", protocol=config)
        instances.append(mission)
        return mission

    monkeypatch.setattr(live, "make_mission", make_mission)
    monkeypatch.setattr(live, "run_scenario", lambda *a, **k: {"status": "COMPLETED"})
    legacy = live.LiveAutonomyFlight("forest_l2_medium")
    screened = live.LiveAutonomyFlight("forest_l2_medium", screened_clearance=True)
    legacy.run(on_sample=lambda _: None, output_folder=tmp_path / "legacy")
    screened.run(on_sample=lambda _: None, output_folder=tmp_path / "screened")
    assert instances[0].audit == "legacy"
    assert type(instances[1].audit).__name__ == "ScreenedContinuousAudit"
    assert instances[1].protocol["clearance_audit_execution"] == "SCREENED_EXACT_CLEARANCE_V1"
    assert legacy.configuration_sha256 != screened.configuration_sha256
