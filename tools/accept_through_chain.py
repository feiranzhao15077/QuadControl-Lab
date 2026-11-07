"""Frozen two-moving-main integration, unchanged historical physical-progress gates."""

import argparse
import json
import os
import traceback
import uuid
from pathlib import Path

from navigation.benchmark import run_scenario
from navigation.through_chain import ThroughChainMission
from tools.accept_cruise_schedule import moving_metrics
from tools.accept_curve_coverage import write
from tools.accept_rolling import read, sha
from tools.accept_rolling_coverage import source_check
from tools.audit_through_chain import audit
from tools.audit_through_fallback import compare_numeric
from visualization.journal import source_snapshot

ROOT = Path(__file__).resolve().parents[1]
SPEC = ROOT / "configs/autonomy/through_chain_v1.json"


def make_mission(spec, role):
    folder = ROOT / "configs/autonomy"
    tier = read(folder / "curve_speed_100_sparse_original_start_v1.json")
    tier["protocol_id"] = spec["protocol_id"] + "-" + role
    return ThroughChainMission(
        tier, {**tier["tasks"][0], "id": "through-chain-" + role},
        read(folder / "phase2_truth_navigation.json"), read(folder / "continuous_curve_v1.json"),
        read(folder / "curve_forward_v1.json") | read(folder / "curve_braking_sight_v1.json"),
        async_settings=spec["async_settings"], through_settings=spec["through_settings"],
        chain_settings=spec["chain_settings"], chain_role=role)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-root", type=Path, required=True)
    parser.add_argument("--protocol", type=Path, default=SPEC)
    args = parser.parse_args()
    for key in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS"):
        assert os.environ.get(key) == "1"
    spec = read(args.protocol)
    for name, digest in spec["dependencies"].items():
        assert sha(ROOT / name) == digest, name
    output = args.output_root / ("through-chain-" + uuid.uuid4().hex)
    output.mkdir()
    (output / "protocol.json").write_bytes(args.protocol.read_bytes())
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
            reporting = spec.get("report_components_before_continuity", False)
            result = audit(path, spec, role, require_continuous_bridge=not reporting)
            if reporting:
                from tools.audit_through_defer import audit_defer
                result["bounded_tracking_defer"] = audit_defer(path, spec)
            result["moving_progress"] = moving_metrics(
                path, result["motion_window"], spec["async_settings"]["targets_enu_m"][-1])
            write(folder / "component-audit.json", result)
            if role == "baseline":
                baseline = Path(spec["qualified_single_baseline"]["manifest"])
                assert sha(baseline) == spec["qualified_single_baseline"]["sha256"]
                result["previous_single_numeric_equality"] = compare_numeric(
                    path, baseline, spec["numeric_files"])
            else:
                performance = {**result["moving_progress"], **result["motion_window"]}
                if reporting:
                    verdicts = {key: {"actual": performance[key], "floor": floor,
                                      "passed": performance[key] >= floor}
                                for key, floor in spec["performance_gates"].items()}
                    verdicts["continuous_bridge"] = {
                        "passed": performance["bridges_last_commit_plus_0_3_s"]}
                    write(folder / "performance-audit.json", verdicts)
                    assert all(v["passed"] for v in verdicts.values()), verdicts
                for key, floor in spec["performance_gates"].items():
                    assert performance[key] >= floor, (key, performance[key], floor)
        except BaseException:
            if mission is not None:
                mission.navigator.close()
            (folder / "error.txt").write_text(traceback.format_exc(), encoding="utf-8")
            result = {"status": "FAIL"}
            if (folder / "component-audit.json").exists():
                result["passed_components"] = read(folder / "component-audit.json")
            paths = list((folder / "flight").glob("*/manifest.json"))
            if len(paths) == 1:
                result["manifest"] = str(paths[0])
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
