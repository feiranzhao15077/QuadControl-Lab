"""Additional real-worker sensor replay; never reclassifies frozen physical failure."""

import argparse
import json
import time
import uuid
from pathlib import Path

import numpy as np

from core.contracts.measurement import ImuMeasurement
from core.contracts.navigation_measurement import HeadingFix, NavigationMeasurements, PositionFix
from navigation.benchmark import ROOT
from navigation.heading_calibration_endurance import load_primary_sensors
from navigation.heading_reference_sensor import HeadingReference
from navigation.heading_shadow_async import AsyncHeadingShadow
from tools.accept_heading_calibration_validation import save
from tools.design_heading_calibration import digest
from tools.study_heading_drift import load_metadata


def run(campaign, output_root):
    frozen = json.loads(campaign.read_text())
    if frozen["status"] != "ASYNC_HEADING_SHADOW_FAIL":
        raise ValueError("This supplemental replay preserves the existing failed physical campaign")
    task = next(r for r in frozen["protocol"]["tasks"] if r["id"] == "async_delayed")
    case = next(r for r in frozen["results"] if r["id"] == task["id"])
    flight = Path(case["physical_manifest"]).parent
    names = ("estimation.jsonl", "heading-reference.jsonl")
    input_hashes = {name: digest(flight / name) for name in names}
    if any(input_hashes[name] != case["physical_files_sha256"][name] for name in names):
        raise ValueError("Original raw sensor evidence changed")
    if any(digest(ROOT / name) != value for name, value in frozen["source_sha256"].items()):
        raise ValueError("Original frozen runtime changed")
    folder = output_root / ("pressure-" + uuid.uuid4().hex)
    folder.mkdir(parents=True)
    result = {
        "status": "RUNNING",
        "scope": "ADDITIONAL_REAL_PROCESS_SENSOR_REPLAY_NO_PHYSICS",
        "original_campaign": str(campaign),
        "original_campaign_sha256": digest(campaign),
        "original_acceptance_status": frozen["status"],
        "physical_trial_count": 0,
        "physical_retries": 0,
        "original_gate_changes": 0,
        "same_original_settings": task["heading_shadow"],
        "inputs_sha256": input_hashes,
        "replay_source_sha256": digest(ROOT / "tools/replay_heading_shadow_async_backpressure.py"),
    }
    target = folder / "manifest.json"
    save(target, result)
    samples = load_primary_sensors(flight / "estimation.jsonl")
    end = samples[-1].time_s
    epochs, gyros = load_metadata(flight / "estimation.jsonl", end, True, True)
    references = {}
    with (flight / "heading-reference.jsonl").open(encoding="utf-8") as stream:
        for line in stream:
            row = json.loads(line)
            if row["delivered"]:
                references[round(row["delivery_time_s"], 9)] = HeadingReference(
                    row["measurement_time_s"],
                    row["heading_rad"],
                    row["sensor_epoch"],
                    row["source"],
                )
    monitor = AsyncHeadingShadow(
        task["heading_shadow"]["monitor"], task["heading_shadow"]["execution"]
    )
    events = []
    busy = False
    tail_started = None
    try:
        for sample in samples:
            t = sample.time_s
            packet = NavigationMeasurements(
                ImuMeasurement(t, np.asarray(gyros[round(t, 9)]), np.asarray(sample.force)),
                PositionFix(t, np.asarray(sample.position))
                if sample.position is not None
                else None,
                HeadingFix(t, sample.heading, sensor_epoch=epochs[round(t, 9)])
                if sample.heading is not None
                else None,
                integrated_dt_s=sample.interval_s,
                delta_velocity_body_mps=sample.delta_velocity,
                delta_angle_body_rad=sample.delta_angle,
            )
            events.extend(monitor.observe(packet, references.get(round(t, 9))))
            if abs(t - 20.0) < 1e-9:
                busy = monitor.worker.busy_event.wait(5.0)  # Replay harness only, outside callback.
                tail_started = time.perf_counter()
        tail_elapsed = time.perf_counter() - tail_started
        pending = monitor.pending["metadata"] if monitor.pending else None
        result.update(
            worker_busy_confirmed=busy,
            tail_ingest_wall_s=tail_elapsed,
            pending_before_close=pending,
            report_before_close=monitor.report(),
        )
    finally:
        event = monitor.close()
        if event:
            events.append(event)
    report = monitor.report()
    checks = {
        "same_fault_real_worker_exercised": busy,
        "one_running_one_pending": report["maximum_inflight_jobs"] == 1
        and report["maximum_pending_jobs"] == 1,
        "latest_pending_is_25s": pending is not None and pending["window_end_s"] == 25.0,
        "no_wait_for_30_second_worker": tail_elapsed < 3.0,
        "expired_result_never_accepted": monitor.evaluations == 0 and monitor.deadlines_missed >= 1,
        "owned_resources_reaped": report["cleanup"]["worker_reaped"]
        and report["cleanup"]["receiver_reaped"],
        "original_evidence_unchanged": digest(campaign) == result["original_campaign_sha256"]
        and all(digest(flight / name) == value for name, value in input_hashes.items()),
        "original_runtime_unchanged": all(
            digest(ROOT / name) == value for name, value in frozen["source_sha256"].items()
        ),
    }
    result.update(
        checks=checks,
        monitor_report=report,
        events=events,
        status="SUPPLEMENTAL_ASYNC_BACKPRESSURE_REPLAY_PASS"
        if all(checks.values())
        else "SUPPLEMENTAL_ASYNC_BACKPRESSURE_REPLAY_FAIL",
    )
    save(target, result)
    print(target)
    print(result["status"], tail_elapsed)
    return target


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--campaign", type=Path, required=True)
    parser.add_argument("--output-root", type=Path, required=True)
    args = parser.parse_args()
    run(args.campaign, args.output_root)
