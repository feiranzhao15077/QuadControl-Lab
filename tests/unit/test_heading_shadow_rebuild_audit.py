"""Full fresh-record audit fixtures catch old-generation and premature reuse passes."""

import copy

import pytest

from navigation.heading_shadow import REBUILD_POSITION_MODEL
from tests.unit.test_heading_position_physical import fixture
from tools.accept_heading_position_physical import monitor_checks
from tools.accept_heading_shadow_rebuild import rebuild_checks


def data(outcome="ACCEPT"):
    base, report, log, task = fixture()
    template = base[0]
    ends = list(map(float, range(20, 65, 5)))
    if outcome == "ACCEPT":
        ends += list(map(float, range(84, 134, 5)))
    events = []
    for job, end in enumerate(ends, 1):
        e = copy.deepcopy(template)
        new = end >= 84
        record = "REBUILT_1" if new else "INITIAL"
        origin = 64.0 if new else 0.0
        e.update(time_s=end + 0.8, record_id=record, record_origin_s=origin)
        e["metadata"].update(
            job_id=job,
            window_start_s=end - 20,
            window_end_s=end,
            generation=2 if new else 0,
            record_id=record,
            record_origin_s=origin,
        )
        f = e["identification"]
        f["initialization"].update(
            model="POSITION_IMU_CORRELATED_GLS_SEED_V2",
            heading_inputs_used=False,
            gyro_bias_convention="ZERO_STARTING_POINT_ONLY_FREE_BIAS_IN_FINAL_FIT",
            iterations=[{"step_rad": 1e-8}],
        )
        f["local_envelope_origin"] = "CORRELATED_POSITION_IMU_SEED_NOT_COARSE_ALIGNMENT"
        events.append(e)
    task.update(
        rebuild_outcome=outcome,
        required_window_ends_s=ends,
        required_expired_ends_s=list(map(float, range(20, 60, 5))),
        record_generations={"INITIAL": 0},
        record_origins={"INITIAL": 0.0},
    )
    task["heading_shadow"]["monitor"]["model"] = REBUILD_POSITION_MODEL
    authority = "ALARM_ONLY_NO_CONTROL_OR_CERTIFICATE_ACTION"
    events.append(
        {
            "time_s": 62.0,
            "status": "UNAVAILABLE_POSITION_AID",
            "available": False,
            "authority": authority,
        }
    )
    report.update(
        record_id="INITIAL",
        record_origin_s=0.0,
        rebuild_history=[],
        rebuild_rejections=0,
        rebuild_verification=None,
        last_sim_available=False,
        last_sim_status="UNAVAILABLE_POSITION_AID",
        last_failure={"time_s": 62.0, "status": "UNAVAILABLE_POSITION_AID"},
    )
    if outcome == "ACCEPT":
        task["record_generations"]["REBUILT_1"] = 2
        task["record_origins"]["REBUILT_1"] = 64.0
        task["required_expired_ends_s"] += list(map(float, range(84, 134, 5)))
        events.append(
            {
                "event": "REBUILD_STARTED",
                "time_s": 64.0,
                "generation": 2,
                "cleared_samples": 4001,
                "status": "WARMUP",
                "available": False,
                "authority": authority,
            }
        )
        first = next(e for e in events if e.get("metadata", {}).get("window_end_s") == 84.0)
        events.append(
            {
                "event": "REBUILD_VALIDATED",
                "time_s": first["time_s"],
                "metadata": copy.deepcopy(first["metadata"]),
                "status": "NO_CHANGE_EVIDENCE",
                "available": True,
                "authority": authority,
            }
        )
        report.update(
            record_id="REBUILT_1",
            record_origin_s=64.0,
            rebuild_history=[{}],
            rebuild_verification={"metadata": copy.deepcopy(first["metadata"])},
            last_sim_status="UNAVAILABLE_RESULT_AGE",
        )
    else:
        task["expected_failure"] = {"status": "UNAVAILABLE_POSITION_AID", "time_s": 62.0}
        report["latched"] = True
        if outcome == "REJECT":
            events.append(
                {
                    "event": "REBUILD_REJECTED",
                    "time_s": 62.1,
                    "rejection_reason": "COMPLETE_CURRENT_AIDS_REQUIRED",
                    "status": "UNAVAILABLE_POSITION_AID",
                    "available": False,
                    "authority": authority,
                }
            )
            report["rebuild_rejections"] = 1
    for end in task["required_expired_ends_s"]:
        original = next(
            e
            for e in events
            if e.get("event") == "RESULT_ACCEPTED" and e["metadata"]["window_end_s"] == end
        )
        events.append(
            {
                "event": "CONCLUSION_EXPIRED",
                "time_s": end + 4.005,
                "metadata": copy.deepcopy(original["metadata"]),
                "status": "UNAVAILABLE_RESULT_AGE",
                "available": False,
                "authority": authority,
            }
        )
    events.sort(key=lambda e: e["time_s"])
    log.update(submitted=133 + len(events), written=133 + len(events))
    return events, report, log, task


@pytest.mark.parametrize("outcome", ["ACCEPT", "NONE", "REJECT"])
def test_all_declared_rebuild_outcomes_pass_complete_audit(outcome):
    events, report, log, task = data(outcome)
    assert all(monitor_checks(events, report, log, task, 133).values())
    assert all(rebuild_checks(events, report, task).values())


@pytest.mark.parametrize(
    "bad",
    [
        "old_generation",
        "old_origin",
        "pre_fence_data",
        "premature_availability",
        "missing_window",
        "old_center",
        "no_request",
        "old_validation",
    ],
)
def test_rebuild_audit_rejects_false_recertification(bad):
    events, report, log, task = data()
    first = next(
        e
        for e in events
        if e.get("event") == "RESULT_ACCEPTED" and e["metadata"]["window_end_s"] == 84.0
    )
    if bad == "old_generation":
        first["metadata"]["generation"] = 0
    elif bad == "old_origin":
        first["metadata"]["record_origin_s"] = 0.0
    elif bad == "pre_fence_data":
        first["metadata"]["window_start_s"] = 63.0
    elif bad == "premature_availability":
        events.append(
            {
                "time_s": 70.0,
                "available": True,
                "status": "NO_CHANGE_EVIDENCE",
                "authority": "ALARM_ONLY_NO_CONTROL_OR_CERTIFICATE_ACTION",
            }
        )
    elif bad == "missing_window":
        events.remove(first)
    elif bad == "old_center":
        first["identification"]["local_envelope_origin"] = (
            "POSITION_IMU_SEED_NOT_FIRST_PACKET_ACCELEROMETER"
        )
    elif bad == "no_request":
        events[:] = [e for e in events if e.get("event") != "REBUILD_STARTED"]
    else:
        next(e for e in events if e.get("event") == "REBUILD_VALIDATED")["metadata"][
            "generation"
        ] = 0
    assert not (
        all(monitor_checks(events, report, log, task, 133).values())
        and all(rebuild_checks(events, report, task).values())
    )
