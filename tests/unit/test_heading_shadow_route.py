"""Longer-route audit positives must pass, and input-stage/availability faults fail."""

import copy
import json

import pytest

from navigation.heading_shadow import GUARDED_POSITION_MODEL
from tests.unit.test_heading_position_physical import fixture
from tools import accept_heading_shadow_route as study


def test_frozen_route_geometry_and_all_pairs_without_running_physics():
    spec = json.loads(study.SPEC.read_text())
    result = study.preflight(spec)
    assert len(result) == 6 and all(v["known_map_envelope_free"] for v in result.values())


@pytest.mark.parametrize("bad", ["pair_seed", "blocked", "count"])
def test_route_preflight_refuses_invalid_design_or_pair(bad):
    spec = json.loads(study.SPEC.read_text())
    if bad == "pair_seed":
        spec["tasks"][1]["noise_seed"] += 1
    elif bad == "count":
        spec["tasks"].pop()
    else:
        spec["physical_design"]["waypoint_offsets_m"][0] = [30, 0, 0]
    with pytest.raises(ValueError):
        study.preflight(spec)


@pytest.mark.parametrize("mode", ["healthy", "single_drop", "persistent_drop"])
@pytest.mark.parametrize("bad_stage", [False, True])
def test_route_audit_accepts_correct_main_outcomes_and_rejects_raw_tap(
    mode, bad_stage, tmp_path, monkeypatch
):
    events, report, log, task = copy.deepcopy(fixture())
    task["heading_shadow"]["sensor"] = {}
    task["heading_shadow"]["monitor"]["model"] = GUARDED_POSITION_MODEL
    for e in events:
        if e.get("event") != "RESULT_ACCEPTED":
            continue
        f = e["identification"]
        f["initialization"].update(
            model="POSITION_IMU_CORRELATED_GLS_SEED_V2",
            heading_inputs_used=False,
            gyro_bias_convention="ZERO_STARTING_POINT_ONLY_FREE_BIAS_IN_FINAL_FIT",
            iterations=[{"step_rad": 1e-8}],
        )
        f["local_envelope_origin"] = "CORRELATED_POSITION_IMU_SEED_NOT_COARSE_ALIGNMENT"
    task.update(
        expected_main_status="FAILED" if mode == "persistent_drop" else "COMPLETED",
        expected_terminal_status="INVALID" if mode == "persistent_drop" else "READY",
        position_transport={"mode": "PASSTHROUGH" if mode == "healthy" else "BURST_DROP"},
    )
    report["position_input_stage"] = (
        "RAW_POSITION_BEFORE_TRANSPORT" if bad_stage else "MAIN_DELIVERED_POSITION_AFTER_TRANSPORT"
    )
    transport = []
    if mode != "healthy":
        task["expected_failure"] = {"status": "UNAVAILABLE_POSITION_AID", "time_s": 62.0}
        report.update(
            latched=True, last_sim_status="UNAVAILABLE_POSITION_AID", last_failure={"time_s": 62.0}
        )
        events.append(
            {
                "time_s": 62.0,
                "status": "UNAVAILABLE_POSITION_AID",
                "authority": "ALARM_ONLY_NO_CONTROL_OR_CERTIFICATE_ACTION",
            }
        )
        log["submitted"] += 1
        log["written"] += 1
        transport = [
            {"time_s": 62.0, "dropped": True, "delivered": None},
            {"time_s": 62.050000000000004, "dropped": False, "delivered": {}},
        ]
    manifest = {
        "status": task["expected_main_status"],
        "physical_state_authority": "FORMAL_PYTHON_PLANT",
        "accepted_controller_sources": {"ESTIMATED": 100},
        "heading_shadow_report": report,
        "heading_shadow_logging_report": log,
        "completed_landing": False,
        "disarmed_at_s": None,
    }
    path = tmp_path / "manifest.json"
    path.write_text(json.dumps(manifest))
    (tmp_path / "samples.csv").write_text("sim_time_s\n62.105\n")
    traces = {
        "heading-shadow.jsonl": events,
        "heading-reference.jsonl": [{}] * 133,
        "position-transport.jsonl": transport,
        "events.jsonl": [
            {
                "kind": "sensor_rejected",
                "time_s": 62.105,
                "reason": "Position or heading aiding is stale",
            }
        ],
        "controls.jsonl": [{"time_s": 62.1}],
        "estimation.jsonl": [{"time_s": 62.1}],
    }
    monkeypatch.setattr(study, "records", lambda p: traces[p.name])
    monkeypatch.setattr(study, "audit_reference", lambda *_, **__: {"passed": True})
    row = {
        "status": "PREFIX_PASS_PENDING_REFUSAL_AUDIT",
        "physical_manifest": str(path),
        "terminal": {"estimator_status": task["expected_terminal_status"]},
        "physical_audit": {},
    }
    if mode == "persistent_drop":
        task["refusal_s"] = 62.105
    study.audit(row, task)
    assert (row["status"] == "CASE_PASS") == (not bad_stage), row["checks"]
