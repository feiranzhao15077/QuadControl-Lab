"""Paired real-record geometry benchmark; no new flight or numerical time change."""

from __future__ import annotations

import argparse
import csv
import hashlib
import json
import statistics
import time
import uuid
from pathlib import Path

import numpy as np

from navigation.screened_clearance import SegmentBoxIndex
from navigation.world import Box, segment_box_distance


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--manifest", type=Path, required=True)
    parser.add_argument("--output-root", type=Path, required=True)
    parser.add_argument("--stride", type=int, default=53)
    parser.add_argument("--rounds", type=int, default=4)
    args = parser.parse_args()
    if args.stride < 1 or args.rounds < 2:
        parser.error("Positive stride and at least two alternating rounds required")
    folder = args.manifest.resolve().parent
    raw_world = json.loads((folder / "audit-world.json").read_text())
    boxes = tuple(Box.parse(row) for row in raw_world["obstacles"])
    index = SegmentBoxIndex(boxes)
    pairs = []
    previous = None
    with (folder / "samples.csv").open(newline="", encoding="utf-8") as stream:
        for row in csv.DictReader(stream):
            current = np.array([float(row[k]) for k in ("px", "py", "pz")])
            if previous is not None and int(row["state_index"]) % args.stride == 0:
                pairs.append((previous, current))
            previous = current
    output = args.output_root.resolve() / ("geometry-" + uuid.uuid4().hex)
    output.mkdir(parents=True, exist_ok=False)
    declaration = {
        "scope": "USED_REAL_RECORDED_SEGMENTS_MICROBENCHMARK_NOT_NEW_FLIGHT",
        "input_manifest": str(args.manifest.resolve()), "box_count": len(boxes),
        "pairs": len(pairs), "stride": args.stride, "rounds": args.rounds,
        "order": "legacy/screened then screened/legacy, alternating",
        "requirement": "Every result bit-identical; median geometry speedup >= 2x",
        "source_csv_sha256": hashlib.sha256((folder / "samples.csv").read_bytes()).hexdigest(),
    }
    (output / "declaration.json").write_text(json.dumps(declaration, indent=2) + "\n")
    timings = {"legacy": [], "screened": []}
    functions = {
        "legacy": lambda a, b: min(segment_box_distance(a, b, box) for box in boxes),
        "screened": index.minimum,
    }
    expected = None
    for round_id in range(args.rounds):
        for name in (("legacy", "screened") if round_id % 2 == 0 else ("screened", "legacy")):
            started = time.perf_counter()
            results = np.array([functions[name](a, b) for a, b in pairs])
            timings[name].append(time.perf_counter() - started)
            if expected is None:
                expected = results
            assert results.tobytes() == expected.tobytes(), "Geometry minimum changed"
    speedup = statistics.median(timings["legacy"]) / statistics.median(timings["screened"])
    result = {
        **declaration, "status": "PASS" if speedup >= 2 else "PERFORMANCE_TARGET_MISSED",
        "timings_s": timings, "median_geometry_speedup": speedup,
        "distance_results_sha256": hashlib.sha256(expected.tobytes()).hexdigest(),
        "all_distance_bytes_identical": True,
    }
    (output / "result.json").write_text(json.dumps(result, indent=2) + "\n")
    print(json.dumps({"output": str(output), **result}), flush=True)
    if speedup < 2:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
