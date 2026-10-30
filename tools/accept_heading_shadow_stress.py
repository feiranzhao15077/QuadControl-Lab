"""One frozen ten-minute paced synthetic shadow stress run; no physical trials."""

import argparse
import gc
import hashlib
import json
import os
import platform
import sys
import time
import traceback
import uuid
import zipfile
from pathlib import Path
from types import SimpleNamespace

import numpy as np

from navigation.benchmark import ROOT
from navigation.heading_shadow import validate_shadow
from navigation.sensing import EstimatedNavigationStream
from tools.accept_heading_calibration_validation import save
from tools.design_heading_calibration import digest
from tools.heading_shadow_stress_support import (
    AllocationLoad,
    AnalyticPackets,
    WindowsMemory,
    packet_values,
)
from tools.heading_shadow_timing import GCTimings, NumericTimings

SPEC = ROOT / "configs/autonomy/heading_shadow_stress_v1.json"


def duration_summary(timings, start, end, limit_ms):
    rows = timings.data[: timings.count]
    selected = rows[(rows["time_s"] >= start) & (rows["time_s"] < end)]
    values = selected["elapsed_ns"] / 1e6
    return (
        {
            "count": len(values),
            "p50_ms": float(np.quantile(values, 0.5)),
            "p99_ms": float(np.quantile(values, 0.99)),
            "maximum_ms": float(values.max()),
            "over_target_count": int(np.count_nonzero(values > limit_ms)),
        }
        if len(values)
        else {"count": 0}
    )


def audit_events(events, config, fault_s, owned_pid):
    accepted = [e for e in events if e.get("event") == "RESULT_ACCEPTED"]
    return {
        "accepted_count": len(accepted),
        "accepted_status_counts": {
            s: sum(e["status"] == s for e in accepted)
            for s in sorted({e["status"] for e in accepted})
        },
        "fresh_identity": all(
            e["metadata"]["primary_epoch"] == config["monitor"]["primary_epoch"]
            and e["metadata"]["reference_epoch"] == config["monitor"]["reference_epoch"]
            and e["metadata"]["generation"] == 0
            and e["metadata"]["job_id"] > 0
            and abs(
                e["metadata"]["window_end_s"]
                - e["metadata"]["window_start_s"]
                - config["monitor"]["window_s"]
            )
            < 1e-9
            and abs(e["time_s"] - e["metadata"]["window_end_s"] - e["result_age_s"]) < 1e-9
            and 0 <= e["result_age_s"] <= config["execution"]["maximum_result_age_s"] + 1e-9
            and e["worker_pid"] == owned_pid
            and e["worker_pid"] != e["metadata"]["actor_pid"]
            for e in accepted
        ),
        "no_acceptance_after_source_fault": all(e["time_s"] < fault_s for e in accepted),
        "source_failure_at_declared_time": any(
            e["status"] == "UNAVAILABLE_REFERENCE_SOURCE" and abs(e["time_s"] - fault_s) < 1e-9
            for e in events
        ),
        "alarm_only": all(
            e["authority"] == "ALARM_ONLY_NO_CONTROL_OR_CERTIFICATE_ACTION" for e in events
        ),
        "expired_conclusions": sum(e.get("event") == "CONCLUSION_EXPIRED" for e in events),
        "discarded_late_results": sum(e.get("event") == "RESULT_DISCARDED_AGE" for e in events),
        "discarded_source_invalid_results": sum(
            e.get("event") == "RESULT_DISCARDED_SOURCE_INVALID" for e in events
        ),
    }


def run(output_root, *, spec_path=SPEC):
    spec = json.loads(spec_path.read_text())
    for name, value in spec["dependencies"].items():
        if digest(ROOT / name) != value:
            raise ValueError("Prerequisite changed: " + name)
    folder = output_root / ("stress-" + uuid.uuid4().hex)
    folder.mkdir(parents=True)
    paths = [
        p
        for directory in ("core", "estimation", "navigation", "tools")
        for p in (ROOT / directory).rglob("*.py")
    ]
    paths += [
        spec_path,
        ROOT / "configs/autonomy/heading_shadow_allocation_v1.json",
        ROOT / "tests/unit/test_heading_shadow_stress.py",
        ROOT / "docs/navigation/heading_shadow_stress_protocol.md",
        ROOT / "requirements-autonomy.lock.txt",
    ]
    frozen = {p.relative_to(ROOT).as_posix(): digest(p) for p in sorted(set(paths))}
    with zipfile.ZipFile(folder / "source.zip", "x", zipfile.ZIP_DEFLATED) as archive:
        for name in frozen:
            archive.write(ROOT / name, name)
    result = {
        "status": "RUNNING",
        "protocol": spec,
        "source_sha256": frozen,
        "source_archive_sha256": digest(folder / "source.zip"),
        "physical_trial_count": 0,
        "attempt_count": 1,
        "hard_realtime_verified": False,
        "python_version": sys.version,
        "numpy_version": np.__version__,
        "platform": platform.platform(),
        "parent_pid": os.getpid(),
    }
    target = folder / "manifest.json"
    save(target, result)
    print(folder, flush=True)
    count = round(spec["duration_s"] / spec["fixture"]["imu_period_s"]) + 1
    timings = {arm["id"]: NumericTimings(count) for arm in spec["services"]}
    for capture in timings.values():
        capture.data.fill(0)  # Touch instrumentation pages before the memory baseline.
    lag = np.zeros(count, dtype=np.float64)
    gc_capture = GCTimings(spec["gc_interval_capacity"])
    telemetry = []
    streams = {}
    load = AllocationLoad(
        spec["allocation_load"]["batch_size"],
        spec["allocation_load"]["period_s"],
        schedule=spec["allocation_load"].get("schedule", "RELATIVE_EVENT_WAIT_V1"),
    )
    memory = None
    capture_registered = False
    raw_digest = hashlib.sha256()
    before_gc = gc.get_stats()
    thresholds, gc_enabled = gc.get_threshold(), gc.isenabled()
    packets = AnalyticPackets(
        spec["fixture"],
        spec["shadow"]["monitor"]["calibration"],
        spec["shadow"]["monitor"]["primary_epoch"],
    )
    raw_stream = (folder / "packets.f64").open("xb")
    try:
        for arm in spec["services"]:
            config = json.loads(json.dumps(spec["shadow"]))
            config["execution"]["worker_fault"] = arm["worker_fault"]
            stream = EstimatedNavigationStream.__new__(EstimatedNavigationStream)
            stream.shadow_sensor, stream.heading_shadow = validate_shadow(config, activate=True)
            stream.shadow_callback_max_wall_s = 0.0
            stream.reference_trace = (folder / (arm["id"] + "-reference.jsonl")).open(
                "x", encoding="utf-8"
            )
            stream.shadow_trace = (folder / (arm["id"] + "-shadow.jsonl")).open(
                "x", encoding="utf-8"
            )
            streams[arm["id"]] = stream
        memory = WindowsMemory(
            [os.getpid()] + [s.heading_shadow.worker.pid for s in streams.values()]
        )
        gc.callbacks.append(gc_capture.callback)
        capture_registered = True
        load.thread.start()
        started = time.perf_counter()
        for index in range(count):
            packet = packets.next()
            t = packet.imu.time_s
            context = SimpleNamespace(
                time_s=t, state=SimpleNamespace(attitude_wb=np.array([1.0, 0.0, 0.0, 0.0]))
            )
            remaining = started + t - time.perf_counter()
            if remaining > 0:
                time.sleep(remaining)
            lag[index] = max(0.0, time.perf_counter() - started - t)
            if spec["allocation_load"]["start_s"] <= t < spec["allocation_load"]["end_s"]:
                load.active.set()
            else:
                load.active.clear()
            for name, stream in streams.items():
                capture = timings[name]
                capture.time_s = t
                capture.call("complete_callback", stream._observe_heading_shadow, packet, context)
            encoded = packet_values(packet).tobytes()
            raw_digest.update(encoded)
            raw_stream.write(encoded)
            if index % round(spec["memory_period_s"] / spec["fixture"]["imu_period_s"]) == 0:
                entry = {
                    "time_s": t,
                    "wall_s": time.perf_counter() - started,
                    "memory_bytes": memory.sample(),
                    "allocation_batches": load.batches,
                    "services": {
                        name: {
                            "status": s.heading_shadow.status,
                            "evaluations": s.heading_shadow.evaluations,
                            "pending_replacements": s.heading_shadow.pending_replacements,
                        }
                        for name, s in streams.items()
                    },
                }
                telemetry.append(entry)
                with (folder / "telemetry.jsonl").open("a", encoding="utf-8") as stream:
                    stream.write(json.dumps(entry) + "\n")
                if index % round(spec["progress_period_s"] / spec["fixture"]["imu_period_s"]) == 0:
                    print("progress", entry, flush=True)
        result["elapsed_wall_s"] = time.perf_counter() - started
        result["packet_count"] = count
    except Exception as error:
        result["error"] = repr(error)
        (folder / "error.txt").write_text(traceback.format_exc(), encoding="utf-8")
    finally:
        raw_stream.close()
        result["load_thread_reaped"] = load.close()
        result["allocation_batches"] = load.batches
        result["allocation_schedule"] = load.schedule
        result["allocation_missed_ticks"] = load.missed_ticks
        if capture_registered:
            gc.callbacks.remove(gc_capture.callback)
        after_gc = gc.get_stats()
        if memory is not None:
            memory.close()
        for name, stream in streams.items():
            event = stream.heading_shadow.close()
            stream.shadow_trace.write(json.dumps(event) + "\n")
            stream.shadow_trace.close()
            stream.reference_trace.close()
            np.save(folder / (name + "-timings.npy"), timings[name].data[: timings[name].count])
        np.save(folder / "release-lag.npy", lag[: packets.index])
        np.save(folder / "gc-intervals.npy", gc_capture.data[: gc_capture.count])
    result["raw_packet_stream_sha256"] = raw_digest.hexdigest()
    result["gc_enabled_and_thresholds_unchanged"] = (
        gc_enabled and gc.isenabled() and thresholds == gc.get_threshold()
    )
    result["gc_capture_overflow"] = gc_capture.overflow
    result["gc_stats_delta"] = [
        {k: after_gc[i][k] - before_gc[i][k] for k in before_gc[i]} for i in range(3)
    ]
    result["gc_maximum_ms_by_generation"] = {
        str(g): max(
            [row["duration_ms"] for row in gc_capture.intervals() if row["generation"] == g]
            or [0.0]
        )
        for g in range(3)
    }
    result["release_lag"] = {
        "maximum_ms": float(lag.max() * 1000),
        "p99_ms": float(np.quantile(lag, 0.99) * 1000),
        "over_imu_period_count": int(np.count_nonzero(lag > spec["fixture"]["imu_period_s"])),
    }
    result["telemetry"] = telemetry
    result["services"] = {}
    for arm in spec["services"]:
        name = arm["id"]
        if name not in streams:
            continue
        events = [
            json.loads(line)
            for line in (folder / (name + "-shadow.jsonl")).read_text().splitlines()
        ]
        audit = audit_events(
            events, spec["shadow"], spec["source_fault_s"], streams[name].heading_shadow.worker.pid
        )
        top = timings[name].top_callbacks()
        for row in top:
            row["overlapping_gc"] = [
                g
                for g in gc_capture.intervals()
                if row["started_ns"] < g["ended_ns"]
                and g["started_ns"] < row["started_ns"] + row["elapsed_ns"]
            ]
        result["services"][name] = {
            "report": streams[name].heading_shadow.report(),
            "audit": audit,
            "stages": timings[name].summary(),
            "top_callbacks": top,
            "phases": {
                phase["id"]: duration_summary(
                    timings[name],
                    phase["start_s"],
                    phase["end_s"],
                    spec["maximum_callback_target_ms"],
                )
                for phase in spec["phases"]
            },
            "timing_count": timings[name].count,
        }
    baseline = next((r for r in telemetry if r["time_s"] == spec["memory_baseline_s"]), None)
    if baseline:
        post = [r for r in telemetry if r["time_s"] >= spec["memory_baseline_s"]]
        result["memory_peak_growth_bytes"] = [
            max(r["memory_bytes"][i] for r in post) - value
            for i, value in enumerate(baseline["memory_bytes"])
        ]
    checks = {
        "complete_run": result.get("packet_count") == count
        and result.get("elapsed_wall_s", 0) >= spec["duration_s"],
        "gc_unchanged_and_capture_bounded": result["gc_enabled_and_thresholds_unchanged"]
        and not gc_capture.overflow,
        "load_exercised_and_reaped": result["load_thread_reaped"]
        and load.batches >= spec["allocation_load"]["minimum_batches"],
        "memory_samples_complete": len(telemetry)
        == round(spec["duration_s"] / spec["memory_period_s"]) + 1,
        "memory_growth_bounded": baseline is not None
        and all(
            result["memory_peak_growth_bytes"][i] <= limit * 1024**2
            for i, limit in enumerate(spec["memory_peak_growth_limits_mib"])
        ),
    }
    for name, service in result["services"].items():
        report, audit = service["report"], service["audit"]
        checks[name + "_lifecycle"] = (
            report["closed"]
            and report["cleanup"]["worker_reaped"]
            and report["cleanup"]["receiver_reaped"]
            and report["cleanup"]["close_wall_s"] <= 2
        )
        checks[name + "_bounded"] = (
            report["maximum_buffered_samples"] == report["numeric_ring_capacity"] == 4001
            and report["retained_python_sensor_samples"] == 0
            and report["maximum_pending_jobs"] <= 1
            and report["maximum_inflight_jobs"] == 1
            and service["timing_count"] == count
        )
        checks[name + "_source_and_identity"] = (
            audit["source_failure_at_declared_time"]
            and audit["no_acceptance_after_source_fault"]
            and audit["fresh_identity"]
            and audit["alarm_only"]
            and report["latched"]
            and report["last_sim_status"] == "UNAVAILABLE_REFERENCE_SOURCE"
        )
    if "normal" in result["services"]:
        audit = result["services"]["normal"]["audit"]
        checks["normal_real_computation_and_expiry"] = (
            audit["accepted_count"] >= spec["minimum_normal_accepted"]
            and audit["expired_conclusions"] >= 1
        )
    if "delayed" in result["services"]:
        service = result["services"]["delayed"]
        checks["delayed_backpressure_and_refusal"] = (
            service["report"]["pending_replacements"] >= 1
            and service["report"]["maximum_pending_jobs"] == 1
            and service["report"]["deadlines_missed"] >= 1
            and service["audit"]["accepted_count"] == 0
            and service["audit"]["discarded_late_results"] >= 1
        )
    checks["both_declared_services"] = len(result["services"]) == len(spec["services"])
    checks["source_unchanged"] = frozen == {name: digest(ROOT / name) for name in frozen}
    result["functional_checks"] = checks
    result["functional_checks_passed"] = all(checks.values()) and "error" not in result
    result["finite_latency_targets_met"] = len(result["services"]) == len(spec["services"]) and all(
        s["stages"].get("complete_callback", {"maximum_ms": float("inf")})["maximum_ms"]
        <= spec["maximum_callback_target_ms"]
        for s in result["services"].values()
    )
    result["status"] = (
        "LONG_SHADOW_STRESS_PASS"
        if result["functional_checks_passed"] and result["finite_latency_targets_met"]
        else "LONG_SHADOW_STRESS_LATENCY_TARGET_NOT_MET"
        if result["functional_checks_passed"]
        else "LONG_SHADOW_STRESS_FAIL"
    )
    result["artifact_sha256"] = {
        p.name: digest(p) for p in sorted(folder.iterdir()) if p.is_file() and p != target
    }
    save(target, result)
    print(result["status"], result["functional_checks"], flush=True)
    return target


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-root", type=Path, required=True)
    parser.add_argument("--spec", type=Path, default=SPEC)
    args = parser.parse_args()
    run(args.output_root, spec_path=args.spec)
