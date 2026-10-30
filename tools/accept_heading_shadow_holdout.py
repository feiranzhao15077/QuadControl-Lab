"""Frozen fresh-input synthetic holdout and live fault-combination checks."""

import argparse
import concurrent.futures
import copy
import json
import platform
import sys
import time
import traceback
import uuid
import zipfile
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace

import numpy as np

from core.state import euler_zyx_from_quaternion, quaternion_from_rotation
from navigation.benchmark import ROOT
from navigation.heading_reference_sensor import SimulatedHeadingReference
from navigation.heading_shadow import compute_heading_window, validate_shadow
from navigation.heading_shadow_log import ProcessShadowLog, write_record
from navigation.heading_shadow_transport import unpack_window
from navigation.sensing import EstimatedNavigationStream
from tools.accept_heading_calibration_validation import save
from tools.accept_heading_shadow_stress import audit_events
from tools.design_heading_calibration import digest
from tools.heading_shadow_holdout_inputs import MotionPackets, kinematics, packet_from_row, wrapped
from tools.heading_shadow_stress_support import packet_values
from tools.heading_shadow_timing import NumericTimings

SPEC = ROOT / "configs/autonomy/heading_shadow_holdout_v1.json"
CACHE = {}


def generate(base, spec, folder):
    folder.mkdir()
    source = MotionPackets(
        base, spec["shadow"]["monitor"]["calibration"], spec["shadow"]["monitor"]["primary_epoch"]
    )
    ref_cfg = copy.deepcopy(spec["shadow"]["sensor"])
    ref_cfg.update(seed=base["reference_seed"], fault=None, bias_rate_radps=0.0)
    sensor = SimulatedHeadingReference(ref_cfg)
    count = round(spec["record_duration_s"] / base["imu_period_s"]) + 1
    with (
        (folder / "packets.f64").open("xb") as raw,
        (folder / "motion-audit.f64").open("xb") as audit,
        (folder / "reference.jsonl").open("x", encoding="utf-8") as refs,
    ):
        for _ in range(count):
            packet = source.next()
            t = packet.imu.time_s
            raw.write(packet_values(packet).tobytes())
            audit.write(np.asarray(source.audit, dtype="<f8").tobytes())
            rotation = kinematics(t, base["motion"])[4]
            yaw = euler_zyx_from_quaternion(quaternion_from_rotation(rotation))[2]
            _, record = sensor.sample(t, yaw)
            if record is not None:
                refs.write(json.dumps(record) + "\n")
    result = {
        "id": base["id"],
        "config": base,
        "packet_count": count,
        "input_sha256": {p.name: digest(p) for p in folder.iterdir() if p.is_file()},
    }
    save(folder / "manifest.json", result)
    return result


def load_base(folder):
    key = str(folder)
    if key not in CACHE:
        p = Path(folder)
        data = np.memmap(p / "packets.f64", dtype="<f8", mode="r").reshape(-1, 19)
        refs = [json.loads(line) for line in (p / "reference.jsonl").read_text().splitlines()]
        CACHE[key] = (data, refs)
    return CACHE[key]


def transform_window(packed, references, variant, spec):
    packed = packed.copy()
    references = references.copy()
    kind = variant["id"]
    rate = variant.get("rate_radps", 0.0)
    if kind in {"PRIMARY_DRIFT", "COMMON_DRIFT"}:
        mask = (packed[:, 15].astype(int) & 8) != 0
        angles = packed[mask, 14] + rate * packed[mask, 0]
        packed[mask, 14] = np.arctan2(np.sin(angles), np.cos(angles))
    if kind in {"REFERENCE_DRIFT", "COMMON_DRIFT"}:
        angles = references[:, 1] + rate * references[:, 0]
        references[:, 1] = np.arctan2(np.sin(angles), np.cos(angles))
    if kind == "GYRO_BIAS":
        mask = (packed[:, 15].astype(int) & 2) != 0
        packed[mask, 7:10] += packed[mask, 10, None] * np.asarray(variant["beta_radps"])
    if kind == "BAD_POSITION":
        mask = (packed[:, 15].astype(int) & 4) != 0
        phase = np.rint(
            packed[mask, 0] / spec["shadow"]["monitor"]["calibration"]["sample_period_s"]
        ).astype(int)
        packed[mask, 11] += np.where(
            phase % 2 == 0, variant["amplitude_m"], -variant["amplitude_m"]
        )
    return packed, references


def classify_fit(fit, variant, weak):
    status = fit["status"]
    expected = ["UNAVAILABLE_SENSOR_INITIALIZATION"] if weak else variant["expected_statuses"]
    return status in expected


def offline_case(task, spec, folder):
    base = task["base"]
    variant = task["variant"]
    end = task["end_s"]
    start = end - spec["shadow"]["monitor"]["window_s"]
    dt = base["imu_period_s"]
    data, ref = load_base(Path(folder) / "inputs" / base["id"])
    packed = data[round(start / dt) : round(end / dt) + 1, 3:]
    references = np.asarray(
        [
            (r["measurement_time_s"], r["heading_rad"])
            for r in ref
            if start - 1e-9 <= r["measurement_time_s"] <= end + 1e-9
        ],
        dtype=np.float64,
    )
    packed, references = transform_window(packed, references, variant, spec)
    target = Path(folder) / "windows" / (task["id"] + ".npz")
    np.savez_compressed(target, samples=packed, references=references)
    result = {
        "id": task["id"],
        "base_id": base["id"],
        "variant": variant["id"],
        "end_s": end,
        "weak": base["weak"],
        "input_snapshot": str(target),
        "input_snapshot_sha256": digest(target),
    }
    try:
        samples, refs = unpack_window(packed, references)
        fit, elapsed = compute_heading_window(spec["shadow"]["monitor"], samples, refs, start)
        result.update(
            fit=fit, evaluation_wall_s=elapsed, passed=classify_fit(fit, variant, base["weak"])
        )
    except Exception as error:
        result.update(passed=False, error=repr(error))
        (Path(folder) / "windows" / (task["id"] + "-error.txt")).write_text(
            traceback.format_exc(), encoding="utf-8"
        )
    save(Path(folder) / "windows" / (task["id"] + ".json"), result)
    return result


def mutate_packet(packet, case):
    t = packet.imu.time_s
    if packet.heading is not None:
        heading = replace(
            packet.heading, yaw_rad=wrapped(packet.heading.yaw_rad + case["primary_rate_radps"] * t)
        )
        if (
            case.get("primary_epoch_change_s") is not None
            and t >= case["primary_epoch_change_s"] - 1e-9
        ):
            heading = replace(heading, sensor_epoch="UNEXPECTED_HOLDOUT_PRIMARY_EPOCH")
        packet = replace(packet, heading=heading)
    if any(case["gyro_bias_radps"]):
        beta = np.asarray(case["gyro_bias_radps"])
        packet = replace(
            packet,
            imu=replace(
                packet.imu,
                angular_velocity_body_radps=packet.imu.angular_velocity_body_radps + beta,
            ),
            delta_angle_body_rad=packet.delta_angle_body_rad + beta * packet.integrated_dt_s
            if packet.delta_angle_body_rad is not None
            else None,
        )
    return packet


def live_case(case, spec, folder):
    path = Path(folder) / "live" / case["id"]
    path.mkdir()
    base = next(b for b in spec["bases"] if b["id"] == case["base_id"])
    data, _ = load_base(Path(folder) / "inputs" / base["id"])
    cfg = copy.deepcopy(spec["shadow"])
    cfg["sensor"].update(
        seed=base["reference_seed"],
        bias_rate_radps=case["reference_rate_radps"],
        fault=case["reference_fault"],
    )
    stream = EstimatedNavigationStream.__new__(EstimatedNavigationStream)
    stream.shadow_sensor, stream.heading_shadow = validate_shadow(cfg, activate=True)
    stream.shadow_callback_max_wall_s = 0.0
    stream.shadow_log = None
    count = round(spec["live_duration_s"] / base["imu_period_s"]) + 1
    timings = NumericTimings(count)
    timings.data.fill(0)
    lag = np.zeros(count)
    result = {"id": case["id"], "case": case, "physical_trial_count": 0}
    try:
        stream.shadow_log = ProcessShadowLog(path, spec["logging"])
        stream.reference_trace, stream.shadow_trace = (
            stream.shadow_log.reference,
            stream.shadow_log.shadow,
        )
        started = time.perf_counter()
        with (
            (path / "packets.f64").open("xb") as raw,
            (path / "primary-source.jsonl").open("x", encoding="utf-8") as primary,
        ):
            for index in range(count):
                packet = mutate_packet(
                    packet_from_row(data[index], cfg["monitor"]["primary_epoch"]), case
                )
                t = packet.imu.time_s
                q = quaternion_from_rotation(kinematics(t, base["motion"])[4])
                context = SimpleNamespace(time_s=t, state=SimpleNamespace(attitude_wb=q))
                remaining = started + t - time.perf_counter()
                if remaining > 0:
                    time.sleep(remaining)
                lag[index] = max(0.0, time.perf_counter() - started - t)
                timings.time_s = t
                timings.call("complete_callback", stream._observe_heading_shadow, packet, context)
                raw.write(packet_values(packet).tobytes())
                if packet.heading is not None:
                    primary.write(
                        json.dumps(
                            {
                                "time_s": t,
                                "heading_rad": packet.heading.yaw_rad,
                                "sensor_epoch": packet.heading.sensor_epoch,
                                "source": packet.heading.source,
                            }
                        )
                        + "\n"
                    )
        result.update(packet_count=count, elapsed_wall_s=time.perf_counter() - started)
    except Exception as error:
        result["error"] = repr(error)
        (path / "error.txt").write_text(traceback.format_exc(), encoding="utf-8")
    finally:
        event = stream.heading_shadow.close()
        if stream.shadow_log:
            try:
                write_record(stream.shadow_trace, event)
            except Exception as error:
                result["close_log_error"] = repr(error)
            result["logging_report"] = stream.shadow_log.close()
        np.save(path / "callback-timings.npy", timings.data[: timings.count])
        np.save(path / "release-lag.npy", lag[: timings.count])
    result["monitor_report"] = stream.heading_shadow.report()
    events = [json.loads(line) for line in (path / "heading-shadow.jsonl").read_text().splitlines()]
    accepted = [e for e in events if e.get("event") == "RESULT_ACCEPTED"]
    result["events"] = events
    result["stages"] = timings.summary()
    result["release_lag"] = {
        "maximum_ms": float(lag.max() * 1000),
        "over_period_count": int(np.count_nonzero(lag > base["imu_period_s"])),
    }
    result["identity_audit"] = audit_events(
        events, cfg, case["expected_failure_s"] or 1e9, stream.heading_shadow.worker.pid
    )
    expected = case["expected_accepted_status"]
    required = case["required_window_ends_s"]
    ends = {e["metadata"]["window_end_s"] for e in accepted}
    report = result["monitor_report"]
    log = result.get("logging_report", {})
    reference_count = sum(1 for _ in (path / "heading-reference.jsonl").open(encoding="utf-8"))
    audit = result["identity_audit"]
    checks = {
        "full_record": result.get("packet_count") == count
        and timings.count == count
        and result.get("elapsed_wall_s", 0) >= spec["live_duration_s"],
        "required_pre_fault_results": set(required) <= ends
        and all(e["status"] == expected for e in accepted),
        "availability_truthful": all(
            e["available"] == (expected != "UNAVAILABLE_LOCAL_MODEL") for e in accepted
        ),
        "fresh_owned_identity_and_authority": audit["fresh_identity"] and audit["alarm_only"],
        "bounded_buffers": report["maximum_buffered_samples"] <= 4001
        and report["numeric_ring_capacity"] == 4001
        and report["retained_python_sensor_samples"] == 0
        and report["maximum_pending_jobs"] <= 1
        and report["maximum_inflight_jobs"] == 1,
        "resources_reaped": report["cleanup"]["worker_reaped"]
        and report["cleanup"]["receiver_reaped"]
        and report["cleanup"]["close_wall_s"] <= 2
        and log.get("worker_reaped", False)
        and log.get("sender_reaped", False)
        and log.get("close_wall_s", 1e9) <= 2,
        "logs_complete": log.get("drained", False)
        and log.get("submitted") == log.get("written") == reference_count + len(events)
        and log.get("maximum_pending_records", 1e9) <= log.get("capacity", 0),
    }
    if case["expected_failure_status"]:
        failures = [e for e in events if e["status"] == case["expected_failure_status"]]
        checks["timely_latched_fault_no_resurrection"] = (
            bool(failures)
            and abs(failures[0]["time_s"] - case["expected_failure_s"]) < 1e-9
            and report["latched"]
            and all(e["time_s"] < case["expected_failure_s"] for e in accepted)
        )
    else:
        checks["no_unexpected_latched_failure"] = not report["latched"]
    if expected == "UNAVAILABLE_LOCAL_MODEL":
        checks["weak_initialization_never_certifies"] = all(
            e["identification"]["status"] == "UNAVAILABLE_SENSOR_INITIALIZATION" for e in accepted
        )
    else:
        expired = {
            e["metadata"]["window_end_s"] for e in events if e.get("event") == "CONCLUSION_EXPIRED"
        }
        checks["earlier_usable_results_expire"] = set(case["required_expired_ends_s"]) <= expired
    result["checks"] = checks
    result["functional_passed"] = (
        "error" not in result and "close_log_error" not in result and all(checks.values())
    )
    result["finite_latency_target_met"] = (
        result["stages"]["complete_callback"]["maximum_ms"] <= spec["maximum_callback_target_ms"]
    )
    result["status"] = "LIVE_CASE_PASS" if result["functional_passed"] else "LIVE_CASE_FAIL"
    result["artifact_sha256"] = {p.name: digest(p) for p in path.iterdir() if p.is_file()}
    save(path / "manifest.json", result)
    return result


def run(output_root):
    spec = json.loads(SPEC.read_text())
    for name, expected in spec["dependencies"].items():
        if digest(ROOT / name) != expected:
            raise ValueError("Prerequisite changed: " + name)
    folder = output_root / ("holdout-" + uuid.uuid4().hex)
    folder.mkdir(parents=True)
    (folder / "inputs").mkdir()
    (folder / "windows").mkdir()
    (folder / "live").mkdir()
    paths = [
        p
        for directory in ("core", "controllers", "simulation", "estimation", "navigation", "tools")
        for p in (ROOT / directory).rglob("*.py")
    ]
    paths += list((ROOT / "configs").rglob("*.json")) + list((ROOT / "configs").rglob("*.yaml"))
    paths += [
        ROOT / "tests/unit/test_heading_shadow_holdout.py",
        ROOT / "docs/navigation/heading_shadow_holdout_protocol.md",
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
        "python_version": sys.version,
        "numpy_version": np.__version__,
        "platform": platform.platform(),
        "physical_trial_count": 0,
        "hard_realtime_verified": False,
        "inputs": [],
        "offline_results": [],
        "live_results": [],
    }
    target = folder / "manifest.json"
    save(target, result)
    print(folder, flush=True)
    for base in spec["bases"]:
        result["inputs"].append(generate(base, spec, folder / "inputs" / base["id"]))
        save(target, result)
    tasks = []
    for base in spec["bases"]:
        for variant in spec["variants"]:
            if base["weak"] and variant["id"] != "NOMINAL":
                continue
            for end in spec["window_ends_s"]:
                tasks.append(
                    {
                        "id": base["id"] + "-" + variant["id"] + "-" + str(int(end)),
                        "base": base,
                        "variant": variant,
                        "end_s": end,
                    }
                )
    with concurrent.futures.ProcessPoolExecutor(max_workers=3) as executor:
        futures = {executor.submit(offline_case, t, spec, str(folder)): t for t in tasks}
        for future in concurrent.futures.as_completed(futures):
            try:
                row = future.result()
            except Exception as error:
                task = futures[future]
                row = {
                    "id": task["id"],
                    "base_id": task["base"]["id"],
                    "variant": task["variant"]["id"],
                    "end_s": task["end_s"],
                    "weak": task["base"]["weak"],
                    "passed": False,
                    "error": repr(error),
                }
                (folder / "windows" / (task["id"] + "-error.txt")).write_text(
                    traceback.format_exc(), encoding="utf-8"
                )
            result["offline_results"].append(row)
            save(target, result)
            if len(result["offline_results"]) % 30 == 0:
                print("offline", len(result["offline_results"]), "/", len(tasks), flush=True)
    with concurrent.futures.ProcessPoolExecutor(max_workers=2) as executor:
        futures = {executor.submit(live_case, c, spec, str(folder)): c for c in spec["live_cases"]}
        for future in concurrent.futures.as_completed(futures):
            try:
                row = future.result()
            except Exception as error:
                case = futures[future]
                row = {
                    "id": case["id"],
                    "status": "LIVE_CASE_ERROR",
                    "functional_passed": False,
                    "finite_latency_target_met": False,
                    "error": repr(error),
                }
                (folder / "live" / (case["id"] + "-error.txt")).write_text(
                    traceback.format_exc(), encoding="utf-8"
                )
            result["live_results"].append(row)
            save(target, result)
            print(row["id"], row["status"], row.get("stages"), flush=True)
    result["source_unchanged"] = all(digest(ROOT / name) == value for name, value in frozen.items())
    result["inputs_unchanged"] = all(
        digest(folder / "inputs" / r["id"] / name) == value
        for r in result["inputs"]
        for name, value in r["input_sha256"].items()
    )
    result["offline_passed"] = len(result["offline_results"]) == spec[
        "expected_offline_cases"
    ] and all(r["passed"] for r in result["offline_results"])
    result["live_functional_passed"] = len(result["live_results"]) == len(
        spec["live_cases"]
    ) and all(r["functional_passed"] for r in result["live_results"])
    result["finite_live_latency_met"] = all(
        r["finite_latency_target_met"] for r in result["live_results"]
    )
    result["status"] = (
        "SHADOW_FRESH_INPUT_HOLDOUT_PASS"
        if result["source_unchanged"]
        and result["inputs_unchanged"]
        and result["offline_passed"]
        and result["live_functional_passed"]
        and result["finite_live_latency_met"]
        else "SHADOW_FRESH_INPUT_HOLDOUT_FAIL"
    )
    save(target, result)
    print(result["status"], flush=True)
    return target


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-root", type=Path, required=True)
    run(parser.parse_args().output_root)
