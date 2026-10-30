"""Component and actual feeder-pickle timings from controlled raw-sensor replay."""

import argparse
import csv
import functools
import gc
import json
import multiprocessing.reduction as reduction
import sys
import threading
import time
import uuid
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np

from core.contracts.measurement import ImuMeasurement
from core.contracts.navigation_measurement import HeadingFix, NavigationMeasurements, PositionFix
from navigation.benchmark import ROOT
from navigation.heading_calibration_endurance import load_primary_sensors
from navigation.heading_shadow import validate_shadow
from navigation.sensing import EstimatedNavigationStream
from tools.accept_heading_calibration_validation import save
from tools.design_heading_calibration import digest
from tools.heading_shadow_timing import GCTimings, NumericTimings, TimedWeakCall
from tools.study_heading_drift import load_metadata


class Timings:
    def __init__(self):
        self.time_s = 0.0
        self.rows = []
        self.pickles = []

    def call(self, stage, function, *args):
        started, cpu = time.perf_counter_ns(), time.thread_time_ns()
        try:
            return function(*args)
        finally:
            self.rows.append(
                {
                    "time_s": self.time_s,
                    "stage": stage,
                    "started_ns": started,
                    "elapsed_ns": time.perf_counter_ns() - started,
                    "cpu_ns": time.thread_time_ns() - cpu,
                }
            )

    def summary(self):
        return {
            name: quantiles([r for r in self.rows if r["stage"] == name])
            for name in sorted({r["stage"] for r in self.rows})
        }

    def top_callbacks(self):
        return sorted(
            (r for r in self.rows if r["stage"] == "complete_callback"),
            key=lambda r: r["elapsed_ns"],
            reverse=True,
        )[:10]


class MeasuredLog:
    def __init__(self, path, timings, name):
        self.stream = path.open("x", encoding="utf-8")
        self.timings = timings
        self.name = name

    def write(self, text):
        return self.timings.call(self.name + "_write", self.stream.write, text)

    def flush(self):
        return self.timings.call(self.name + "_flush", self.stream.flush)

    def close(self):
        self.stream.close()


def quantiles(rows):
    values = np.asarray([r["elapsed_ns"] for r in rows]) / 1e6
    return {
        "count": len(values),
        "p50_ms": float(np.quantile(values, 0.5)),
        "p99_ms": float(np.quantile(values, 0.99)),
        "maximum_ms": float(values.max()),
        "maximum_cpu_ms": max(r["cpu_ns"] for r in rows) / 1e6,
    }


def run(
    campaign,
    output_root,
    repeats,
    model,
    *,
    weak_instrumentation=False,
    capture_mode="OBJECT_ROWS",
    capture_gc=False,
):
    """Historical frozen callers retain strong wrappers; new CLI defaults to weak."""
    original = json.loads(campaign.read_text())
    task = next(r for r in original["protocol"]["tasks"] if r["id"] == "async_nominal")
    case = next(r for r in original["results"] if r["id"] == "async_nominal")
    flight = Path(case["physical_manifest"]).parent
    hashes = {name: digest(flight / name) for name in ("estimation.jsonl", "samples.csv")}
    if any(value != case["physical_files_sha256"][name] for name, value in hashes.items()):
        raise ValueError("Raw profiling input changed")
    folder = output_root / ("latency-" + uuid.uuid4().hex)
    folder.mkdir(parents=True)
    result = {
        "status": "RUNNING",
        "scope": "TIMED_SENSOR_REPLAY_NO_PHYSICS_NO_MATRIX_WORK_IN_PARENT",
        "campaign": str(campaign),
        "campaign_sha256": digest(campaign),
        "input_sha256": hashes,
        "repeats_declared_before_run": repeats,
        "execution_model": model,
        "capture_mode": capture_mode,
        "capture_gc": capture_gc,
        "timing_wrapper": "WEAK_METHOD_WRAPPERS"
        if weak_instrumentation
        else "ORIGINAL_STRONG_WRAPPERS",
        "python_version": sys.version,
        "numpy_version": np.__version__,
        "runs": [],
        "source_sha256": {
            p: digest(ROOT / p)
            for p in [
                "navigation/sensing.py",
                "navigation/heading_shadow.py",
                "navigation/heading_shadow_async.py",
                "navigation/heading_shadow_worker.py",
                "navigation/heading_shadow_transport.py",
                "tools/profile_heading_shadow_latency.py",
                "tools/heading_shadow_timing.py",
            ]
        },
    }
    save(folder / "manifest.json", result)
    print(folder, flush=True)
    samples = load_primary_sensors(flight / "estimation.jsonl")
    epochs, gyros = load_metadata(flight / "estimation.jsonl", samples[-1].time_s, True, True)
    quaternions = {0.0: np.array([1.0, 0.0, 0.0, 0.0])}
    with (flight / "samples.csv").open(encoding="utf-8", newline="") as stream:
        for row in csv.DictReader(stream):
            t = float(row["sim_time_s"])
            if abs(t / 0.005 - round(t / 0.005)) < 1e-8:
                quaternions[round(t, 9)] = np.array(
                    [float(row[k]) for k in ("qw", "qx", "qy", "qz")]
                )
    config = json.loads(json.dumps(task["heading_shadow"]))
    config["execution"]["model"] = model
    config["execution"]["worker_fault"] = {"kind": "DELAY", "seconds": 30.0}
    for index in range(repeats):
        if capture_mode not in {"OBJECT_ROWS", "NUMERIC"}:
            raise ValueError("Unknown timing capture mode")
        timings = NumericTimings(len(samples) * 7 + 64) if capture_mode == "NUMERIC" else Timings()
        gc_timing = GCTimings(max(64, len(samples) // 10))
        stream = EstimatedNavigationStream.__new__(EstimatedNavigationStream)
        stream.shadow_sensor, stream.heading_shadow = validate_shadow(config, activate=True)
        stream.shadow_callback_max_wall_s = 0.0
        stream.reference_trace = MeasuredLog(
            folder / f"reference-{index}.jsonl", timings, "reference"
        )
        stream.shadow_trace = MeasuredLog(folder / f"shadow-{index}.jsonl", timings, "shadow")
        real_sample, real_observe = stream.shadow_sensor.sample, stream.heading_shadow.observe
        wrap_method = TimedWeakCall if weak_instrumentation else functools.partial
        stream.shadow_sensor.sample = wrap_method(timings.call, "reference_sample", real_sample)
        stream.heading_shadow.observe = wrap_method(timings.call, "observer", real_observe)
        real_dumps = reduction.ForkingPickler.dumps

        def measured_pickle(value, protocol=None, *, real_dumps=real_dumps, timings=timings):
            started, cpu = time.perf_counter_ns(), time.thread_time_ns()
            dumped = real_dumps(value, protocol)
            if isinstance(value, dict) and "metadata" in value:
                timings.pickles.append(
                    {
                        "metadata": value["metadata"],
                        "started_ns": started,
                        "elapsed_ns": time.perf_counter_ns() - started,
                        "cpu_ns": time.thread_time_ns() - cpu,
                        "bytes": len(dumped),
                        "thread": threading.current_thread().name,
                    }
                )
            return dumped

        try:
            before_gc = gc.get_stats()
            gc_enabled, gc_thresholds = gc.isenabled(), gc.get_threshold()
            if capture_gc:
                gc.callbacks.append(gc_timing.callback)
            with patch.object(reduction.ForkingPickler, "dumps", new=staticmethod(measured_pickle)):
                for sample in samples:
                    t = sample.time_s
                    timings.time_s = t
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
                    context = SimpleNamespace(
                        time_s=t, state=SimpleNamespace(attitude_wb=quaternions[round(t, 9)])
                    )
                    timings.call(
                        "complete_callback", stream._observe_heading_shadow, packet, context
                    )
                busy = stream.heading_shadow.worker.busy_event.wait(5.0)
        finally:
            after_gc = gc.get_stats()
            if capture_gc:
                gc.callbacks.remove(gc_timing.callback)
            stream.heading_shadow.close()
            stream.reference_trace.close()
            stream.shadow_trace.close()
        stages = timings.summary()
        top = timings.top_callbacks()
        for row in top:
            row["overlaps_pickle"] = any(
                row["started_ns"] < p["started_ns"] + p["elapsed_ns"]
                and p["started_ns"] < row["started_ns"] + row["elapsed_ns"]
                for p in timings.pickles
            )
            row["overlapping_gc"] = [
                interval
                for interval in gc_timing.intervals()
                if row["started_ns"] < interval["ended_ns"]
                and interval["started_ns"] < row["started_ns"] + row["elapsed_ns"]
            ]
        entry = {
            "index": index,
            "stages": stages,
            "feeder_pickles": timings.pickles,
            "top_callbacks": top,
            "worker_busy_confirmed": busy,
            "monitor_report": stream.heading_shadow.report(),
            "gc_intervals": gc_timing.intervals(),
            "gc_enabled_through_run": gc_enabled and gc.isenabled(),
            "gc_thresholds_unchanged": gc_thresholds == gc.get_threshold(),
            "gc_capture_overflow": gc_timing.overflow,
            "gc_stats_delta": [
                {key: after_gc[i][key] - before_gc[i][key] for key in before_gc[i]}
                for i in range(len(before_gc))
            ],
            "timing_capacity": len(timings.data) if capture_mode == "NUMERIC" else None,
            "timing_rows": timings.count if capture_mode == "NUMERIC" else len(timings.rows),
        }
        result["runs"].append(entry)
        save(folder / "manifest.json", result)
        print(index, stages["complete_callback"], timings.pickles, flush=True)
    result["source_unchanged"] = all(
        digest(ROOT / p) == value for p, value in result["source_sha256"].items()
    )
    result["inputs_unchanged"] = all(
        digest(flight / name) == value for name, value in hashes.items()
    )
    result["status"] = (
        "LATENCY_PROFILE_COMPLETE"
        if result["source_unchanged"] and result["inputs_unchanged"]
        else "LATENCY_PROFILE_CHANGED_INPUT"
    )
    save(folder / "manifest.json", result)
    return folder / "manifest.json"


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--campaign", type=Path, required=True)
    parser.add_argument("--output-root", type=Path, required=True)
    parser.add_argument("--repeats", type=int, default=5)
    parser.add_argument("--model", default="ASYNC_HEADING_SHADOW_V1")
    parser.add_argument("--historical-strong-wrappers", action="store_true")
    parser.add_argument("--historical-object-timings", action="store_true")
    parser.add_argument("--capture-gc", action="store_true")
    args = parser.parse_args()
    run(
        args.campaign,
        args.output_root,
        args.repeats,
        args.model,
        weak_instrumentation=not args.historical_strong_wrappers,
        capture_mode="OBJECT_ROWS" if args.historical_object_timings else "NUMERIC",
        capture_gc=args.capture_gc,
    )
