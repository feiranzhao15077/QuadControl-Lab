"""Serial A/B validation of full M4 front-depth mission runtime."""

import argparse
import json
import os
import traceback
import uuid
from pathlib import Path

from navigation.benchmark import run_scenario
from navigation.braking_sight import BrakingSightMission
from navigation.continuous_curve import ROOT, SPEC as CURVE_SPEC
from navigation.runtime_curve import RuntimeSightMission
from tools.accept_braking_sight import SPEC as SIGHT_SPEC, audit
from tools.accept_curve_coverage import write
from tools.accept_curve_forward import SPEC as FRONT_SPEC, frozen
from tools.accept_rolling import read, sha
from tools.accept_rolling_coverage import source_check
from visualization.journal import source_snapshot

SPEC = ROOT / "configs/autonomy/curve_shared_stage_v1.json"


def fly(output, spec, mode):
    mission_type = RuntimeSightMission if mode == "shared" else BrakingSightMission
    mission = mission_type(read(CURVE_SPEC), spec, "sight_nominal")
    folder = output / mode
    folder.mkdir()
    try:
        run_scenario(mission.case["id"], estimated=True, mission=mission, output_root=folder,
                     measurement_noise=mission.protocol["measurement_noise"])
    except Exception:
        (folder / "flight-exception.txt").write_text(traceback.format_exc(), encoding="utf-8")
    path, = folder.glob("*/manifest.json")
    manifest = read(path)
    seconds = manifest["mission_physical_final"]["time_s"]
    wall = manifest["elapsed_wall_s"]
    result = {"mode": mode, "status": manifest["status"], "manifest": str(path),
              "manifest_sha256": sha(path), "wall_s": wall, "sim_s": seconds,
              "rtf": seconds/wall, "state_sha256": manifest["state_sha256"],
              "samples": manifest["sample_count"]}
    write(folder / "trial.json", result)
    print(json.dumps(result), flush=True)
    return result, path, manifest


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-root", required=True, type=Path)
    args = parser.parse_args()
    for key in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS"):
        if os.environ.get(key) != "1":
            parser.error(f"Set {key}=1 for the serial runtime comparison")
    config = read(SPEC)
    for relative, digest in config["dependencies"].items():
        assert sha(ROOT / relative) == digest
    sight = {**read(FRONT_SPEC), **read(SIGHT_SPEC)}
    reference_path, reference = frozen(config["historical_sight"])
    hashes = {name: sha(reference_path.with_name(name)) for name in config["equivalent_files"]}
    output = args.output_root.resolve() / ("shared-stage-" + uuid.uuid4().hex)
    output.mkdir(parents=True, exist_ok=False)
    (output / "protocol.json").write_bytes(SPEC.read_bytes())
    source = source_snapshot(ROOT, output / "source.zip")
    write(output / "source.json", source)
    print(json.dumps({"output": str(output)}), flush=True)
    try:
        trials = [fly(output, sight, mode) for mode in config["order"]]
        source_check(output)
        for trial, path, m in trials:
            assert trial["status"] == "COMPLETED"
            for key in ("state_sha256", "sample_count", "metrics", "estimation_metrics",
                        "continuous_audit", "final_state", "mission_physical_final"):
                assert m[key] == reference[key], (trial["mode"], key)
            for name, digest in hashes.items():
                assert sha(path.with_name(name)) == digest, (trial["mode"], name)
        old, new = [item[0] for item in trials]
        path = trials[-1][1]
        assert trials[-1][2]["known_map_protocol"]["reference_execution"] == "PREPARED_CURVE_DERIVATIVES_V1"
        verified = audit(path, {**sight, "plant_execution": "SHARED_RK_STAGE_V3"},
                         "sight_nominal", None)
        report = {
            "status": "EXACT_SERIAL_RUNTIME_PASS",
            "output": str(output), "source_commit": source["base_commit"],
            "protocol_sha256": sha(output / "protocol.json"),
            "source_zip_sha256": sha(output / "source.zip"), "trials": [old, new],
            "elapsed_reduction_fraction": 1-new["wall_s"]/old["wall_s"],
            "rtf_target": config["engineering_rtf_target"],
            "rtf_target_met": new["rtf"] >= config["engineering_rtf_target"],
            "equivalent_files": hashes, "optimized_audits": verified,
        }
        write(output / "result.json", report)
        print(json.dumps({"status": report["status"], "output": str(output),
                          "rtf": new["rtf"], "wall_reduction": report["elapsed_reduction_fraction"]}),
              flush=True)
    except BaseException:
        (output / "acceptance-error.txt").write_text(traceback.format_exc(), encoding="utf-8")
        raise


if __name__ == "__main__":
    main()
