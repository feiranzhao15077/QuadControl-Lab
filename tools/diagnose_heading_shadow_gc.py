"""New GC-instrumented diagnostic, preserving the original failed latency target."""

import argparse
import contextlib
import gc
import json
import threading
import time
import uuid
from pathlib import Path

from navigation.benchmark import ROOT
from tools import profile_heading_shadow_latency as profiler
from tools.accept_heading_calibration_validation import save
from tools.design_heading_calibration import digest


def run(campaign, output_root):
    original = json.loads(campaign.read_text())
    if original["status"] != "PACKED_SHADOW_LATENCY_TARGET_NOT_MET":
        raise ValueError("Expected the preserved original timing-target miss")
    folder = output_root / ("gc-" + uuid.uuid4().hex)
    folder.mkdir(parents=True)
    result = {
        "status": "RUNNING",
        "scope": "NEW_GC_DIAGNOSTIC_NOT_ACCEPTANCE_RETRY",
        "original_manifest": str(campaign),
        "original_manifest_sha256": digest(campaign),
        "original_status_unchanged": original["status"],
        "physical_trials": 0,
        "arm_repeats_declared_before_run": 5,
        "arms": [],
        "diagnostic_source_sha256": digest(ROOT / "tools/diagnose_heading_shadow_gc.py"),
        "weak_wrapper_source_sha256": digest(ROOT / "tools/heading_shadow_timing.py"),
    }
    save(folder / "manifest.json", result)
    print(folder, flush=True)
    for mode in ("ORIGINAL_STRONG_WRAPPERS", "WEAK_METHOD_WRAPPERS"):
        gc.collect()  # Both diagnostic arms start after cleanup, outside measured callbacks.
        intervals = []
        active = {}

        def record(phase, info, *, active=active, intervals=intervals):
            generation = info["generation"]
            if phase == "start":
                active[generation] = time.perf_counter_ns()
            elif generation in active:
                start = active.pop(generation)
                intervals.append(
                    {
                        "generation": generation,
                        "start_ns": start,
                        "end_ns": time.perf_counter_ns(),
                        "thread": threading.current_thread().name,
                        "collected": info["collected"],
                    }
                )

        gc.callbacks.append(record)
        try:
            with (
                (folder / (mode + ".log")).open("x", encoding="utf-8") as log,
                contextlib.redirect_stdout(log),
            ):
                path = profiler.run(
                    Path(original["protocol"]["profile_campaign"]),
                    folder,
                    5,
                    "ASYNC_HEADING_SHADOW_PACKED_V2",
                    weak_instrumentation=mode == "WEAK_METHOD_WRAPPERS",
                )
        finally:
            gc.callbacks.remove(record)
        profile = json.loads(path.read_text())
        overlaps = []
        for run in profile["runs"]:
            for callback in run["top_callbacks"]:
                matched = [
                    g
                    for g in intervals
                    if g["start_ns"] < callback["started_ns"] + callback["elapsed_ns"]
                    and callback["started_ns"] < g["end_ns"]
                ]
                overlaps.append(
                    {
                        "run": run["index"],
                        "sim_time_s": callback["time_s"],
                        "callback_ms": callback["elapsed_ns"] / 1e6,
                        "collections": [
                            {
                                "generation": g["generation"],
                                "duration_ms": (g["end_ns"] - g["start_ns"]) / 1e6,
                                "collected": g["collected"],
                            }
                            for g in matched
                        ],
                    }
                )
        result["arms"].append(
            {
                "mode": mode,
                "profile_manifest": str(path),
                "profile_sha256": digest(path),
                "callback_maxima_ms": [
                    r["stages"]["complete_callback"]["maximum_ms"] for r in profile["runs"]
                ],
                "gc_intervals": intervals,
                "top_callback_gc_overlaps": overlaps,
            }
        )
        save(folder / "manifest.json", result)
        print(
            mode,
            result["arms"][-1]["callback_maxima_ms"],
            [r for r in overlaps if r["callback_ms"] > 5],
            flush=True,
        )
    result["original_manifest_unchanged"] = digest(campaign) == result["original_manifest_sha256"]
    result["status"] = "GC_LATENCY_DIAGNOSTIC_COMPLETE"
    save(folder / "manifest.json", result)
    return folder / "manifest.json"


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--campaign", type=Path, required=True)
    parser.add_argument("--output-root", type=Path, required=True)
    args = parser.parse_args()
    run(args.campaign, args.output_root)
