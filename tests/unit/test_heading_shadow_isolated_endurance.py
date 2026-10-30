"""Endurance audit cannot confuse returned fits, lost windows and usable conclusions."""

import copy

import pytest

from tools.accept_heading_shadow_isolated_endurance import audit_endurance


def fixture():
    spec = {
        "duration_s": 30.0,
        "fixture": {"imu_period_s": 0.005},
        "shadow": {"sensor": {"period_s": 0.2}},
        "expected_window_ends_s": [20.0, 25.0],
        "expected_packet_sha256": "raw",
        "expected_reference_sha256": "ref",
    }
    events = []
    for job, end in enumerate(spec["expected_window_ends_s"], start=1):
        metadata = {"job_id": job, "window_end_s": end}
        events += [
            {
                "event": "RESULT_ACCEPTED",
                "metadata": metadata,
                "status": "NO_CHANGE_EVIDENCE",
                "available": True,
            },
            {"event": "CONCLUSION_EXPIRED", "metadata": metadata},
        ]
    report = {
        "functional_checks_passed": True,
        "packet_count": 6001,
        "elapsed_wall_s": 30.001,
        "raw_packet_stream_sha256": "raw",
        "logging_report": {"drained": True, "submitted": 155, "written": 155},
    }
    return spec, events, report


def check(spec, events, report, **kwargs):
    values = {
        "reference_count": 151,
        "shadow_count": 4,
        "packet_hash": "raw",
        "reference_hash": "ref",
        **kwargs,
    }
    return audit_endurance(report, events, spec, **values)


def test_complete_usable_cadence_and_acknowledged_files_pass():
    assert all(check(*fixture()).values())


@pytest.mark.parametrize(
    "bad",
    [
        "unavailable",
        "missing",
        "duplicate_window",
        "duplicate_job",
        "expiry",
        "ack",
        "duration",
        "raw",
        "reference",
    ],
)
def test_rejects_incomplete_or_mislabeled_results_even_if_old_summary_claims_pass(bad):
    spec, events, report = copy.deepcopy(fixture())
    kwargs = {}
    if bad == "unavailable":
        events[0].update(status="UNAVAILABLE_LOCAL_MODEL", available=False)
    elif bad == "missing":
        events.pop(2)
    elif bad == "duplicate_window":
        events[2]["metadata"]["window_end_s"] = 20.0
    elif bad == "duplicate_job":
        events[2]["metadata"]["job_id"] = 1
    elif bad == "expiry":
        events.pop(1)
    elif bad == "ack":
        report["logging_report"]["written"] -= 1
    elif bad == "duration":
        report["elapsed_wall_s"] = 29.99
    elif bad == "raw":
        kwargs["packet_hash"] = "different"
    else:
        kwargs["reference_hash"] = "different"
    assert not all(check(spec, events, report, **kwargs).values())
