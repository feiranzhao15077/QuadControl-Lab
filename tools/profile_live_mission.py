"""Profile an explicitly interrupted, unchanged live-mission prefix, retaining data."""

from __future__ import annotations

import argparse
import cProfile
import hashlib
import json
import math
import pstats
import time
import uuid
from pathlib import Path

from visualization.live_autonomy import LiveAutonomyFlight


class ProfileComplete(KeyboardInterrupt):
    """Declared diagnostic stop, not a completed autonomous mission."""


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-root", type=Path, required=True)
    parser.add_argument("--start-s", type=float, default=40.0)
    parser.add_argument("--end-s", type=float, default=41.0)
    parser.add_argument("--screened-clearance", action="store_true")
    args = parser.parse_args()
    if not (
        math.isfinite(args.start_s) and math.isfinite(args.end_s)
        and 0 <= args.start_s < args.end_s <= 255
        and all(abs(t * 1000 - round(t * 1000)) < 1e-9
                for t in (args.start_s, args.end_s))
    ):
        parser.error("Select an increasing millisecond-aligned interval within 0..255 s")
    output = args.output_root.resolve() / ("profile-" + uuid.uuid4().hex)
    output.mkdir(parents=True, exist_ok=False)
    declared = {
        "kind": "DIAGNOSTIC_PREFIX_NOT_FULL_FLIGHT_ACCEPTANCE",
        "case_id": "forest_l2_medium", "profile_interval_s": [args.start_s, args.end_s],
        "declared_stop_s": args.end_s,
        "screened_clearance": args.screened_clearance,
        "scope": "HEADLESS_FORMAL_PLANT_NO_VIEWER_PACING_CPROFILE_OVERHEAD_PRESENT",
    }
    (output / "declaration.json").write_text(json.dumps(declared, indent=2) + "\n")
    profiler = cProfile.Profile()
    enabled = False
    started = time.perf_counter()

    def observe(sample):
        nonlocal enabled
        if sample.sim_time_s >= args.end_s - 1e-12:
            profiler.disable()
            raise ProfileComplete("declared profiling prefix ended")
        if not enabled and sample.sim_time_s >= args.start_s - 1e-12:
            profiler.enable()
            enabled = True

    print(json.dumps({"output": str(output), **declared}), flush=True)
    try:
        LiveAutonomyFlight("forest_l2_medium", screened_clearance=args.screened_clearance).run(
            on_sample=observe, output_folder=output / "flight"
        )
        raise RuntimeError("Flight ended before the declared diagnostic stop")
    except ProfileComplete:
        pass
    finally:
        profiler.disable()
        profiler.dump_stats(str(output / "profile.pstats"))
    manifest_path = next((output / "flight").glob("*/manifest.json"))
    manifest = json.loads(manifest_path.read_text())
    assert manifest["status"] == "INTERRUPTED" and enabled
    assert manifest["sample_count"] == round(args.end_s * 1000)
    stats = pstats.Stats(profiler)
    functions = [
        {"file": key[0], "line": key[1], "function": key[2], "primitive_calls": data[0],
         "calls": data[1], "self_s": data[2], "cumulative_s": data[3]}
        for key, data in stats.stats.items()
    ]
    summary = {
        **declared, "physical_manifest": str(manifest_path),
        "prefix_wall_s": time.perf_counter() - started,
        "profile_total_s": stats.total_tt,
        "top_cumulative": sorted(functions, key=lambda row: row["cumulative_s"], reverse=True)[:35],
        "top_self": sorted(functions, key=lambda row: row["self_s"], reverse=True)[:25],
        "physical_prefix_state_sha256": manifest["state_sha256"],
        "source_snapshot_sha256": hashlib.sha256(
            manifest_path.with_name("source.zip").read_bytes()
        ).hexdigest(),
    }
    (output / "profile-summary.json").write_text(json.dumps(summary, indent=2) + "\n")
    print(json.dumps({"output": str(output), "profile_total_s": stats.total_tt,
                      "top_self": summary["top_self"][:6]}), flush=True)


if __name__ == "__main__":
    main()
