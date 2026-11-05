"""Paired cold-map certificate replay against the archived Unity V5 implementation."""

import argparse
import importlib.util
from pathlib import Path
import time
import uuid
import zipfile

import numpy as np

from navigation.batched_view_map import BatchedViewObservedMap
from navigation.curve_runway_limited import split_runway_proof
from tools.accept_curve_coverage import write
from tools.accept_rolling import read, sha
from tools.replay_curve_latency import snapshot

ROOT = Path(__file__).resolve().parents[1]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-root", required=True, type=Path)
    args = parser.parse_args()
    out = args.output_root / ("prepared-volume-replay-" + uuid.uuid4().hex)
    out.mkdir(parents=True)
    previous = read(ROOT / "results/autonomy/curve_speed_100_viewer_summary.json")["accepted_source"]
    archive = Path(previous["path"])
    assert sha(archive) == previous["sha256"]
    with zipfile.ZipFile(archive) as recorded:
        data = recorded.read("navigation/batched_view_map.py")
    baseline_file = out / "baseline_batched_view_map.py"
    baseline_file.write_bytes(data)
    module_spec = importlib.util.spec_from_file_location("baseline_batched_view_map", baseline_file)
    baseline = importlib.util.module_from_spec(module_spec)
    module_spec.loader.exec_module(baseline)
    original = read(ROOT / "results/autonomy/curve_speed_100_sparse_original_start_summary.json")
    coverage = read(ROOT / "results/autonomy/curve_speed_100_sparse_coverage_summary.json")
    cases = [original["manifest"], *(entry["manifest"] for entry in coverage["trials"])]
    results = []
    for evidence in cases:
        manifest = Path(evidence["path"])
        assert sha(manifest) == evidence["sha256"]
        item = snapshot(manifest, lambda e: e["kind"] == "curve_plan_committed" and "prior_certificate_sha256" in e)
        limits = {"speed_mps": 1., "acceleration_mps2": .485, "jerk_mps3": .99}
        timings = {"baseline": [], "prepared": []}
        for order in (("baseline", "prepared"), ("prepared", "baseline")) * 6:
            for mode in order:
                cls = baseline.BatchedViewObservedMap if mode == "baseline" else BatchedViewObservedMap
                space = cls(item.map_settings)
                space.__dict__.update(vars(item.space))
                space.certified_capsules = item.space.certified_capsules.copy()
                started = time.perf_counter()
                proof = split_runway_proof(space, item.curve, item.stop_s, limits,
                                           item.depth, 2, started + 2.)
                assert proof["certificate_sha256"] == item.event["proof"]["certificate_sha256"]
                assert space.certify(item.curve.start_m, item.curve.end_m, item.depth)[0]
                timings[mode].append(time.perf_counter() - started)
        summary = {mode: {"median_s": float(np.median(values)), "p95_s": float(np.percentile(values, 95))}
                   for mode, values in timings.items()}
        results.append({"manifest": evidence, "certificate_sha256": proof["certificate_sha256"],
                        "timings_s": timings, "summary": summary})
        print(summary, flush=True)
    write(out / "result.json", {"scope": "Three recorded observation contexts, twelve alternating cold-map pairs each.",
                                "baseline_archive": previous, "baseline_module_sha256": sha(baseline_file),
                                "results": results})
    print(out, flush=True)


if __name__ == "__main__":
    main()
