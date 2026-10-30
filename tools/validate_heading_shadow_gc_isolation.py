"""Three-arm GC boundary study, followed by one physical logging/base pair."""

import argparse
import concurrent.futures
import functools
import gc
import hashlib
import json
import multiprocessing as mp
import os
import time
import traceback
import uuid
import zipfile
from pathlib import Path
from types import SimpleNamespace

import numpy as np

from navigation.benchmark import ROOT
from navigation.heading_shadow import validate_shadow
from navigation.heading_shadow_log import ProcessShadowLog, write_record
from navigation.sensing import EstimatedNavigationStream
from tools.accept_heading_bias_application import certificates
from tools.accept_heading_bias_failure import run_case
from tools.accept_heading_calibration_validation import save
from tools.accept_heading_shadow_async import audit_case
from tools.accept_heading_shadow_stress import audit_events, duration_summary
from tools.design_heading_calibration import digest
from tools.heading_shadow_gc_pressure import CyclePressure, pressured_logger
from tools.heading_shadow_stress_support import AnalyticPackets, WindowsMemory, packet_values
from tools.heading_shadow_timing import GCTimings, NumericTimings

SPEC = ROOT / "configs/autonomy/heading_shadow_gc_isolation_v1.json"


def run_arm(arm, spec, folder):
    folder.mkdir()
    cfg = json.loads(json.dumps(spec["shadow"]))
    count = round(spec["duration_s"] / spec["fixture"]["imu_period_s"]) + 1
    timings = NumericTimings(count)
    timings.data.fill(0)
    lag = np.zeros(count)
    gc_capture = GCTimings(spec["pressure"]["gc_capacity"])
    active = mp.get_context("spawn").Event()
    pressure = (
        CyclePressure(spec["pressure"], active) if arm["pressure_owner"] == "PARENT" else None
    )
    stream = EstimatedNavigationStream.__new__(EstimatedNavigationStream)
    stream.shadow_sensor, stream.heading_shadow = validate_shadow(cfg, activate=True)
    stream.shadow_callback_max_wall_s = 0.0
    stream.shadow_log = None
    memory = None
    report = {"arm": arm, "status": "RUNNING", "telemetry": []}
    registered = False
    packet_hash = hashlib.sha256()
    packets = AnalyticPackets(
        spec["fixture"], cfg["monitor"]["calibration"], cfg["monitor"]["primary_epoch"]
    )
    try:
        if arm["logging"] == "PROCESS":
            target = functools.partial(
                pressured_logger, pressure_config=spec["pressure"], active=active
            )
            kwargs = {"worker_target": target} if pressure is None else {}
            stream.shadow_log = ProcessShadowLog(folder, spec["logging"], **kwargs)
            stream.reference_trace, stream.shadow_trace = (
                stream.shadow_log.reference,
                stream.shadow_log.shadow,
            )
        else:
            stream.reference_trace = (folder / "heading-reference.jsonl").open(
                "x", encoding="utf-8"
            )
            stream.shadow_trace = (folder / "heading-shadow.jsonl").open("x", encoding="utf-8")
        pids = [os.getpid(), stream.heading_shadow.worker.pid]
        if stream.shadow_log:
            pids.append(stream.shadow_log.pid)
        report["pids"] = pids
        memory = WindowsMemory(pids)
        if pressure:
            pressure.thread.start()
        thresholds = gc.get_threshold()
        gc_enabled = gc.isenabled()
        gc.callbacks.append(gc_capture.callback)
        registered = True
        started = time.perf_counter()
        with (folder / "packets.f64").open("xb") as raw:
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
                if t == spec["pressure"]["start_s"]:
                    active.set()
                if t == spec["pressure"]["end_s"]:
                    active.clear()
                timings.time_s = t
                timings.call("complete_callback", stream._observe_heading_shadow, packet, context)
                encoded = packet_values(packet).tobytes()
                packet_hash.update(encoded)
                raw.write(encoded)
                if index % round(spec["memory_period_s"] / spec["fixture"]["imu_period_s"]) == 0:
                    entry = {
                        "time_s": t,
                        "wall_s": time.perf_counter() - started,
                        "memory_bytes": memory.sample(),
                        "evaluations": stream.heading_shadow.evaluations,
                        "status": stream.heading_shadow.status,
                    }
                    report["telemetry"].append(entry)
                    with (folder / "telemetry.jsonl").open("a", encoding="utf-8") as output:
                        output.write(json.dumps(entry) + "\n")
                    if t % 30 == 0:
                        print(arm["id"], entry, flush=True)
        report.update(packet_count=count, elapsed_wall_s=time.perf_counter() - started)
    except Exception as error:
        report["error"] = repr(error)
        (folder / "error.txt").write_text(traceback.format_exc(), encoding="utf-8")
    finally:
        active.clear()
        if pressure:
            report["pressure"] = pressure.close()
        if registered:
            gc.callbacks.remove(gc_capture.callback)
            report["parent_gc_unchanged"] = (
                gc_enabled and gc.isenabled() and thresholds == gc.get_threshold()
            )
        if memory:
            memory.close()
        event = stream.heading_shadow.close()
        if hasattr(stream, "shadow_trace"):
            write_record(stream.shadow_trace, event)
            stream.reference_trace.close()
            stream.shadow_trace.close()
        if stream.shadow_log:
            report["logging_report"] = stream.shadow_log.close()
        np.save(folder / "callback-timings.npy", timings.data[: timings.count])
        np.save(folder / "release-lag.npy", lag[: packets.index])
        np.save(folder / "parent-gc.npy", gc_capture.data[: gc_capture.count])
    if pressure is None and (folder / "logger-pressure.json").exists():
        report["pressure"] = json.loads((folder / "logger-pressure.json").read_text())
    events = [
        json.loads(line) for line in (folder / "heading-shadow.jsonl").read_text().splitlines()
    ]
    audit = audit_events(events, cfg, spec["source_fault_s"], stream.heading_shadow.worker.pid)
    report.update(
        monitor_report=stream.heading_shadow.report(),
        audit=audit,
        stages=timings.summary(),
        raw_packet_stream_sha256=packet_hash.hexdigest(),
        parent_gc_overflow=gc_capture.overflow,
        parent_gc_count=gc_capture.count,
        parent_gc_gen2_count=sum(int(row[2]) == 2 for row in gc_capture.data[: gc_capture.count]),
    )
    report["phases"] = {
        p["id"]: duration_summary(
            timings, p["start_s"], p["end_s"], spec["maximum_callback_target_ms"]
        )
        for p in spec["phases"]
    }
    top = timings.top_callbacks()
    for row in top:
        row["overlapping_parent_gc"] = [
            g
            for g in gc_capture.intervals()
            if row["started_ns"] < g["ended_ns"]
            and g["started_ns"] < row["started_ns"] + row["elapsed_ns"]
        ]
    report["top_callbacks"] = top
    report["release_lag"] = {
        "maximum_ms": float(lag.max() * 1000),
        "p99_ms": float(np.quantile(lag, 0.99) * 1000),
        "over_imu_period_count": int(np.count_nonzero(lag > spec["fixture"]["imu_period_s"])),
    }
    baseline = next(
        (r for r in report["telemetry"] if r["time_s"] == spec["memory_baseline_s"]), None
    )
    if baseline:
        post = [r for r in report["telemetry"] if r["time_s"] >= spec["memory_baseline_s"]]
        growth = [
            max(r["memory_bytes"][i] for r in post) - value
            for i, value in enumerate(baseline["memory_bytes"])
        ]
        report["memory_peak_growth_bytes"] = growth
    else:
        growth = None
    if pressure is None and (folder / "logger-gc.npy").exists():
        child_gc = np.load(folder / "logger-gc.npy")
        report["logger_gc_gen2_count"] = int(np.count_nonzero(child_gc[:, 2] == 2))
        report["logger_gc_maximum_ms"] = (
            float(np.max(child_gc[:, 1] - child_gc[:, 0]) / 1e6) if len(child_gc) else 0.0
        )
    monitor = report["monitor_report"]
    pressure_report = report.get("pressure", {})
    usable = audit["accepted_status_counts"].get("NO_CHANGE_EVIDENCE", 0)
    checks = {
        "complete": report.get("packet_count") == count
        and timings.count == count
        and report.get("elapsed_wall_s", 0) >= spec["duration_s"],
        "parent_gc_enabled_unchanged_bounded": report.get("parent_gc_unchanged", False)
        and not gc_capture.overflow,
        "pressure_exercised": pressure_report.get("batches", 0)
        >= spec["pressure"]["minimum_batches"]
        and pressure_report.get("thread_reaped", False)
        and pressure_report.get("retained_cycles") == spec["pressure"]["retained_cycles"],
        "natural_gen2_observed_in_pressure_owner": report["parent_gc_gen2_count"] >= 1
        if pressure
        else report.get("logger_gc_gen2_count", 0) >= 1,
        "usable_results_and_expiry": usable >= spec["minimum_usable_results"]
        and usable == audit["accepted_count"]
        and audit["expired_conclusions"] >= 1,
        "source_and_identity": audit["fresh_identity"]
        and audit["alarm_only"]
        and audit["source_failure_at_declared_time"]
        and audit["no_acceptance_after_source_fault"]
        and monitor["latched"],
        "bounded_observer": monitor["maximum_buffered_samples"]
        == monitor["numeric_ring_capacity"]
        == 4001
        and monitor["retained_python_sensor_samples"] == 0
        and monitor["maximum_inflight_jobs"] == 1
        and monitor["maximum_pending_jobs"] <= 1,
        "observer_reaped": monitor["cleanup"]["worker_reaped"]
        and monitor["cleanup"]["receiver_reaped"]
        and monitor["cleanup"]["close_wall_s"] <= 2,
        "memory_samples": len(report["telemetry"])
        == round(spec["duration_s"] / spec["memory_period_s"]) + 1,
        "memory_growth": growth is not None
        and all(
            v <= limit * 1024**2
            for v, limit in zip(growth, spec["memory_limits_mib"][: len(growth)], strict=True)
        ),
    }
    if stream.shadow_log:
        log = report["logging_report"]
        checks["bounded_drained_logger"] = (
            log["drained"] and log["worker_reaped"] and log["sender_reaped"]
        )
        checks["bounded_drained_logger"] &= (
            log["maximum_pending_records"] <= log["capacity"] and log["close_wall_s"] <= 2
        )
    if pressure is None:
        checks["child_gc_unchanged_bounded"] = (
            pressure_report.get("gc_enabled", False)
            and pressure_report.get("gc_thresholds_unchanged", False)
            and not pressure_report.get("gc_overflow", True)
        )
    report["functional_checks"] = checks
    report["functional_checks_passed"] = all(checks.values()) and "error" not in report
    report["finite_latency_target_met"] = (
        report["stages"]["complete_callback"]["maximum_ms"] <= spec["maximum_callback_target_ms"]
    )
    report["status"] = (
        "ARM_FUNCTIONAL_PASS" if report["functional_checks_passed"] else "ARM_FUNCTIONAL_FAIL"
    )
    report["artifact_sha256"] = {p.name: digest(p) for p in sorted(folder.iterdir()) if p.is_file()}
    save(folder / "manifest.json", report)
    print(arm["id"], report["status"], report["stages"], checks, flush=True)
    return report


def run(output_root):
    spec = json.loads(SPEC.read_text())
    for name, value in spec["dependencies"].items():
        if digest(ROOT / name) != value:
            raise ValueError("Prerequisite changed: " + name)
    folder = output_root / ("gc-isolation-" + uuid.uuid4().hex)
    folder.mkdir(parents=True)
    paths = [
        p
        for directory in ("core", "controllers", "simulation", "estimation", "navigation", "tools")
        for p in (ROOT / directory).rglob("*.py")
    ]
    paths += list((ROOT / "configs").rglob("*.json")) + list((ROOT / "configs").rglob("*.yaml"))
    paths += [
        ROOT / "tests/unit/test_heading_shadow_log.py",
        ROOT / "tests/unit/test_heading_shadow_gc_pressure.py",
        ROOT / "docs/navigation/heading_shadow_gc_isolation_protocol.md",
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
        "arms": [],
        "physical_results": [],
        "hard_realtime_verified": False,
    }
    target = folder / "manifest.json"
    save(target, result)
    print(folder, flush=True)
    for arm in spec["arms"]:
        # Fresh parent per arm avoids accumulated GC/heap history across conditions.
        with concurrent.futures.ProcessPoolExecutor(max_workers=1) as executor:
            row = executor.submit(run_arm, arm, spec, folder / arm["id"]).result()
        result["arms"].append(row)
        save(target, result)
    old = json.loads((ROOT / "configs/autonomy/heading_bias_application_v1.json").read_text())
    certificate = certificates(old)["positive"]
    with concurrent.futures.ProcessPoolExecutor(max_workers=2) as executor:
        futures = [
            executor.submit(run_case, t, spec, certificate, folder / t["id"]) for t in spec["tasks"]
        ]
        for future in concurrent.futures.as_completed(futures):
            result["physical_results"].append(future.result())
            save(target, result)
    rows = {r["id"]: r for r in result["physical_results"]}
    for task in spec["tasks"]:
        row = rows[task["id"]]
        audit_case(row, task)
        if "heading_shadow" in task:
            manifest = json.loads(Path(row["physical_manifest"]).read_text())
            row["logging_report"] = manifest["heading_shadow_logging_report"]
            if not row["logging_report"]["drained"]:
                row["status"] = "CASE_FAIL"
        save(folder / task["id"] / "result.json", row)
    a, b = [
        Path(rows[name]["physical_manifest"]).parent
        for name in ("nominal_baseline", "process_log_nominal")
    ]
    result["physical_files_bit_identical"] = {
        name: (a / name).read_bytes() == (b / name).read_bytes()
        for name in (
            "samples.csv",
            "controls.jsonl",
            "estimation.jsonl",
            "heading-perturbation.jsonl",
        )
    }
    result["historical_state_identical"] = (
        rows["nominal_baseline"]["physical_audit"]["physical_state_sha256"]
        == spec["historical_state_sha256"]
    )
    result["source_unchanged"] = all(digest(ROOT / name) == value for name, value in frozen.items())
    result["same_raw_input_all_arms"] = (
        len({r["raw_packet_stream_sha256"] for r in result["arms"]}) == 1
    )
    result["same_reference_bytes_all_arms"] = (
        len({r["artifact_sha256"]["heading-reference.jsonl"] for r in result["arms"]}) == 1
    )
    functional = (
        result["source_unchanged"]
        and result["same_raw_input_all_arms"]
        and result["same_reference_bytes_all_arms"]
        and all(r["functional_checks_passed"] for r in result["arms"])
        and len(rows) == 2
        and all(r["status"] == "CASE_PASS" for r in rows.values())
        and all(result["physical_files_bit_identical"].values())
        and result["historical_state_identical"]
    )
    result["functional_checks_passed"] = functional
    result["isolated_workload_finite_latency_met"] = result["arms"][-1][
        "finite_latency_target_met"
    ] and (
        rows["process_log_nominal"]["monitor_report"]["maximum_stream_callback_wall_s"] * 1000
        <= spec["maximum_callback_target_ms"]
    )
    result["status"] = (
        "GC_PROCESS_BOUNDARY_STUDY_PASS"
        if functional and result["isolated_workload_finite_latency_met"]
        else "GC_PROCESS_BOUNDARY_LATENCY_TARGET_NOT_MET"
        if functional
        else "GC_PROCESS_BOUNDARY_STUDY_FAIL"
    )
    save(target, result)
    print(result["status"], flush=True)
    return target


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-root", type=Path, required=True)
    run(parser.parse_args().output_root)
