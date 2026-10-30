"""Integration audit must reject unavailable positives, missing fits and lost logs."""

import copy

import pytest

from tools.accept_heading_position_physical import case_spec, monitor_checks


def fixture():
    cfg = {
        "monitor": {
            "model": "ALARM_ONLY_HEADING_SHADOW_POSITION_SEED_V2",
            "primary_epoch": "primary",
            "reference_epoch": "ref",
            "calibration": {"maximum_linearization_correction_rad": 0.02},
            "decision": {"maximum_whitened_residual_rms": 2.0},
        },
        "execution": {"maximum_result_age_s": 4.0},
    }
    task = {
        "heading_shadow": cfg,
        "expectation": "NORMAL",
        "expected_accepted_status": "NO_CHANGE_EVIDENCE",
        "required_window_ends_s": [20.0, 25.0],
        "required_expired_ends_s": [20.0],
    }
    events = []
    for job, end in enumerate([20.0, 25.0], start=1):
        meta = {
            "job_id": job,
            "window_start_s": end - 20,
            "window_end_s": end,
            "generation": 0,
            "primary_epoch": "primary",
            "reference_epoch": "ref",
            "actor_pid": 1,
        }
        events.append(
            {
                "event": "RESULT_ACCEPTED",
                "time_s": end + 0.8,
                "metadata": meta,
                "result_age_s": 0.8,
                "worker_pid": 2,
                "status": "NO_CHANGE_EVIDENCE",
                "available": True,
                "authority": "ALARM_ONLY_NO_CONTROL_OR_CERTIFICATE_ACTION",
                "identification": {
                    "status": "NO_DRIFT_EVIDENCE_IN_THIS_RECORD",
                    "initialization": {
                        "model": "POSITION_IMU_CURVATURE_SEED_V1",
                        "status": "SEEDED",
                    },
                    "local_envelope_origin": "POSITION_IMU_SEED_NOT_FIRST_PACKET_ACCELEROMETER",
                    "local_correction_envelope_rad": 0.003,
                    "whitened_residual_rms": 1.0,
                },
            }
        )
    events.insert(
        1,
        {
            "event": "CONCLUSION_EXPIRED",
            "metadata": events[0]["metadata"],
            "status": "UNAVAILABLE_RESULT_AGE",
            "authority": "ALARM_ONLY_NO_CONTROL_OR_CERTIFICATE_ACTION",
        },
    )
    report = {
        "execution_model": "ASYNC_HEADING_SHADOW_NUMERIC_ONLY_V3",
        "owned_worker_pid": 2,
        "maximum_buffered_samples": 4001,
        "numeric_ring_capacity": 4001,
        "retained_python_sensor_samples": 0,
        "maximum_inflight_jobs": 1,
        "maximum_pending_jobs": 0,
        "closed": True,
        "available": False,
        "latched": False,
        "alarms": 0,
        "last_sim_available": True,
        "cleanup": {"worker_reaped": True, "receiver_reaped": True, "close_wall_s": 0.01},
    }
    log = {
        "drained": True,
        "submitted": 136,
        "written": 136,
        "worker_reaped": True,
        "sender_reaped": True,
        "maximum_pending_records": 2,
        "capacity": 64,
        "close_wall_s": 0.03,
        "terminated": False,
    }
    return events, report, log, task


def test_complete_position_mode_audit_accepts_expected_results():
    assert all(monitor_checks(*fixture(), reference_count=133).values())


@pytest.mark.parametrize(
    "bad",
    [
        "unavailable",
        "legacy_model",
        "legacy_seed",
        "missing_window",
        "old_result",
        "lost_log",
        "residual",
    ],
)
def test_integration_audit_refuses_false_positive_pass(bad):
    events, report, log, task = copy.deepcopy(fixture())
    if bad == "unavailable":
        events[0].update(status="UNAVAILABLE_LOCAL_MODEL", available=False)
    elif bad == "legacy_model":
        task["heading_shadow"]["monitor"]["model"] = "ALARM_ONLY_HEADING_SHADOW_V1"
    elif bad == "legacy_seed":
        events[0]["identification"]["initialization"]["model"] = "OLD"
    elif bad == "missing_window":
        events.pop()
    elif bad == "old_result":
        events[0]["result_age_s"] = 5.0
    elif bad == "lost_log":
        log["written"] -= 1
    else:
        events[0]["identification"]["whitened_residual_rms"] = 2.1
    assert not all(monitor_checks(events, report, log, task, 133).values())


def test_hover_override_is_explicit_and_does_not_modify_shared_spec():
    spec = {
        "physical_design": {
            "distance_m": 0.35,
            "cycles": 1,
            "segment_duration_s": 4.15,
            "hold_s": 5.0,
        },
        "noise_seed": 3,
    }
    task = {"physical_design_override": {"distance_m": 0.0}}
    result = case_spec(spec, task)
    assert result["physical_design"] == {**spec["physical_design"], "distance_m": 0.0}
    assert (
        spec["physical_design"]["distance_m"] == 0.35 and result["noise_seed"] == spec["noise_seed"]
    )


def test_real_initialization_refusal_is_a_failed_positive_without_audit_exception():
    events, report, log, task = fixture()
    events[0].update(status="UNAVAILABLE_LOCAL_MODEL", available=False)
    events[0]["identification"] = {
        "status": "UNAVAILABLE_SENSOR_INITIALIZATION",
        "initialization": {
            "model": "POSITION_IMU_CURVATURE_SEED_V1",
            "status": "INSUFFICIENT_CURVATURE_EXCITATION",
        },
    }
    checks = monitor_checks(events, report, log, task, 133)
    assert not checks["truthful_expected_results"] and not checks["final_local_gates_unchanged"]
