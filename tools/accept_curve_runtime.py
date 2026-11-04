"""Measure serial full-flight throughput and verify exact M3 physical equivalence."""

import argparse
import json
import os
import platform
import time
import traceback
import uuid
from pathlib import Path

from navigation.benchmark import run_scenario
from navigation.continuous_curve import ROOT, SPEC as M3_SPEC, ContinuousCurveMission
from tools.accept_curve_coverage import write
from tools.accept_rolling import read, sha
from tools.accept_rolling_coverage import audit_physics, source_check
from tools.audit_curve_timing import audit_depth_timing
from visualization.journal import source_snapshot

SPEC = ROOT / "configs/autonomy/curve_runtime_v1.json"
PREPARED = "PREPARED_HELD_ROTOR_WRENCH_V1"


def recorded_reference(spec):
    entry = spec["historical_m3"]
    path = Path(entry["manifest"])
    assert sha(path) == entry["manifest_sha256"]
    assert sha(path.with_name("samples.csv")) == entry["samples_sha256"]
    m = read(path)
    assert m["status"] == "COMPLETED" and m["state_sha256"] == entry["state_sha256"]
    return path, m


def run_trial(output, mode):
    folder = output / mode
    folder.mkdir()
    started = time.perf_counter()
    try:
        mission = ContinuousCurveMission(read(M3_SPEC), "nominal")
        if mode == "prepared":
            mission.protocol["plant_execution"] = PREPARED
        run_scenario(mission.case["id"], mission=mission, estimated=True,
                     measurement_noise=mission.protocol["measurement_noise"], output_root=folder)
    except Exception:
        (folder / "flight-exception.txt").write_text(traceback.format_exc(), encoding="utf-8")
    paths = list(folder.glob("*/manifest.json"))
    assert len(paths) == 1, f"Expected one manifest under {folder}"
    path = paths[0]
    manifest = read(path)
    trial = {"mode": mode, "manifest": str(path), "manifest_sha256": sha(path),
             "physical_status": manifest["status"], "wall_with_setup_s": time.perf_counter()-started,
             "active_runner_wall_s": manifest["elapsed_wall_s"],
             "sim_time_s": manifest["mission_physical_final"]["time_s"]}
    trial["headless_rtf"] = trial["sim_time_s"] / trial["active_runner_wall_s"]
    write(folder / "trial.json", trial)
    print(json.dumps(trial), flush=True)
    assert manifest["status"] == "COMPLETED"
    return trial, path, manifest


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-root", required=True, type=Path)
    args = parser.parse_args()
    for key in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS"):
        if os.environ.get(key) != "1":
            parser.error(f"Set {key}=1 for the declared serial comparison")
    spec = read(SPEC)
    for relative, digest in spec["dependencies"].items():
        assert sha(ROOT / relative) == digest, f"Frozen dependency changed: {relative}"
    reference_path, reference = recorded_reference(spec)
    output = args.output_root.resolve() / ("curve-runtime-" + uuid.uuid4().hex)
    output.mkdir(parents=True, exist_ok=False)
    (output / "protocol.json").write_bytes(SPEC.read_bytes())
    source = source_snapshot(ROOT, output / "source.zip")
    write(output / "source.json", source)
    print(json.dumps({"output": str(output)}), flush=True)
    try:
        trials = [run_trial(output, mode) for mode in spec["trial_order"]]
        source_check(output)
        file_hashes = {name: sha(reference_path.with_name(name)) for name in spec["equivalent_files"]}
        for _, path, manifest in trials:
            for key in ("state_sha256", "sample_count", "final_state", "mission_physical_final",
                        "metrics", "estimation_metrics", "continuous_audit", "dt_physics_s"):
                assert manifest[key] == reference[key], f"{path} differs at {key}"
            for name, digest in file_hashes.items():
                assert sha(path.with_name(name)) == digest, f"{path} differs in {name}"
        old, new = [t[0] for t in trials]
        path = trials[-1][1]
        assert trials[-1][2]["known_map_protocol"]["plant_execution"] == PREPARED
        physical = audit_physics(path)
        timing = audit_depth_timing(path, spec["timing"])
        write(output / "timing.json", timing)
        report = {"status": "EXACT_THROUGHPUT_AND_TIMING_PASS", "output": str(output),
                  "cpu": os.environ.get("PROCESSOR_IDENTIFIER", platform.processor()),
                  "source_commit": source["base_commit"], "source_zip_sha256": sha(output / "source.zip"),
                  "protocol_sha256": sha(output / "protocol.json"), "trials": [t[0] for t in trials],
                  "state_sha256": reference["state_sha256"], "equivalent_files": file_hashes,
                  "elapsed_reduction_fraction": 1-new["active_runner_wall_s"]/old["active_runner_wall_s"],
                  "rtf_target": spec["engineering_headless_rtf_target"],
                  "rtf_target_met": new["headless_rtf"] >= spec["engineering_headless_rtf_target"],
                  "physical_audits": {k: v["status"] for k, v in physical.items()},
                  "timing_sha256": sha(output / "timing.json"), "timing": timing}
        write(output / "result.json", report)
        print(json.dumps({"status": report["status"], "output": str(output),
                          "headless_rtf": new["headless_rtf"]}), flush=True)
    except BaseException:
        (output / "acceptance-error.txt").write_text(traceback.format_exc(), encoding="utf-8")
        raise


if __name__ == "__main__":
    main()
