"""Frozen single moving endpoint and genuine tail-fault closed-loop flights."""

import argparse
import json
import os
import traceback
import uuid
from pathlib import Path

from navigation.benchmark import run_scenario
from navigation.through_live import ThroughLiveMission
from tools.accept_curve_coverage import write
from tools.accept_rolling import read, sha
from tools.accept_rolling_coverage import source_check
from tools.audit_through_live import audit
from visualization.journal import source_snapshot

ROOT = Path(__file__).resolve().parents[1]
SPEC = ROOT / "configs/autonomy/through_live_v1.json"


def make_mission(spec, role):
    folder = ROOT / "configs/autonomy"
    tier = read(folder / "curve_speed_100_sparse_original_start_v1.json")
    tier["protocol_id"] = spec["protocol_id"] + "-" + role
    return ThroughLiveMission(
        tier, {**tier["tasks"][0], "id": "through-live-" + role},
        read(folder / "phase2_truth_navigation.json"), read(folder / "continuous_curve_v1.json"),
        read(folder / "curve_forward_v1.json") | read(folder / "curve_braking_sight_v1.json"),
        async_settings=spec["async_settings"], through_settings=spec["through_settings"], role=role)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-root", type=Path, required=True)
    args = parser.parse_args()
    for name in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS"):
        assert os.environ.get(name) == "1"
    spec = read(SPEC)
    for name, digest in spec["dependencies"].items():
        assert sha(ROOT / name) == digest, name
    output = args.output_root / ("through-live-" + uuid.uuid4().hex)
    output.mkdir()
    (output / "protocol.json").write_bytes(SPEC.read_bytes())
    write(output / "source.json", source_snapshot(ROOT, output / "source.zip"))
    print(output, flush=True)
    results = []
    for role in spec["roles"]:
        folder = output / role
        folder.mkdir()
        mission = None
        try:
            mission = make_mission(spec, role)
            try:
                run_scenario(mission.case["id"], estimated=True, mission=mission,
                             output_root=folder / "flight",
                             measurement_noise=mission.protocol["measurement_noise"])
            except BaseException:
                (folder / "flight-exception.txt").write_text(
                    traceback.format_exc(), encoding="utf-8")
            finally:
                mission.navigator.close()
            (path,) = (folder / "flight").glob("*/manifest.json")
            result = audit(path, spec, role)
        except BaseException:
            if mission is not None:
                mission.navigator.close()
            (folder / "error.txt").write_text(traceback.format_exc(), encoding="utf-8")
            paths = list((folder / "flight").glob("*/manifest.json"))
            result = {"status": "FAIL", "manifest": str(paths[0]) if len(paths) == 1 else None}
        write(folder / "result.json", result)
        results.append({"role": role, **result})
        print(json.dumps(results[-1]), flush=True)
        if result["status"] != "PASS":
            break
    source_check(output)
    verdict = {"status": "PASS" if len(results) == len(spec["roles"])
               and all(r["status"] == "PASS" for r in results) else "FAIL",
               "results": results, "unrun": spec["roles"][len(results):]}
    write(output / "result.json", verdict)
    if verdict["status"] != "PASS":
        raise SystemExit(1)


if __name__ == "__main__":
    main()
