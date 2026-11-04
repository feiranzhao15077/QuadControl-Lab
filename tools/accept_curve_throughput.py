"""Pair archived and optimized M4 execution on identical physical work."""

import argparse
import json
import os
import statistics
import subprocess
import sys
import traceback
import uuid
from pathlib import Path

from navigation.benchmark import run_scenario
from navigation.continuous_curve import ROOT, SPEC as CURVE_SPEC
from navigation.runtime_curve import ScreenedPlanningSightMission
from tools.accept_braking_sight import SPEC as SIGHT_SPEC, audit
from tools.accept_curve_coverage import write
from tools.accept_curve_forward import SPEC as FRONT_SPEC, frozen
from tools.accept_rolling import read, rows, sha
from tools.accept_rolling_coverage import source_check
from tools.benchmark_shared_rk_stage import inputs, trial
from tools.replay_curve_latency import timeout_event
from visualization.journal import source_snapshot

SPEC = ROOT / "configs/autonomy/curve_throughput_v1.json"


def run_worker(kind, source, output, *args):
    launcher = "import runpy,sys; runpy.run_path(sys.argv.pop(1),run_name='__main__')"
    log_path = (output / f"component-{args[-1]}.log" if kind == "component-worker"
                else output.with_suffix(".log"))
    with log_path.open("x", encoding="utf-8") as log:
        subprocess.run(
            [sys.executable, "-c", launcher, str(Path(__file__).resolve()), kind,
             str(output), *map(str, args)],
            cwd=source, stdout=log, stderr=subprocess.STDOUT, check=True,
        )


def fly(output, reference, spec):
    output.mkdir()
    sight = {**read(FRONT_SPEC), **read(SIGHT_SPEC)}
    mission = ScreenedPlanningSightMission(read(CURVE_SPEC), sight, "sight_nominal")
    assert mission.navigator.protocol["planner"]["timeout_s"] == spec["flight_deadline_s"]
    assert sight["sight"]["active_planning_budget_s"] == spec["flight_deadline_s"]
    try:
        run_scenario(mission.case["id"], estimated=True, mission=mission, output_root=output,
                     measurement_noise=mission.protocol["measurement_noise"])
    except Exception:
        (output / "flight-exception.txt").write_text(traceback.format_exc(), encoding="utf-8")
    path, = output.glob("*/manifest.json")
    events = list(rows(path.with_name("events.jsonl")))
    timeouts = [e for e in events if timeout_event(e)
                or e.get("outcome") == "ACTIVE_CURVE_TIMEOUT_KEEP_PRIOR"]
    exact = {name: sha(path.with_name(name)) == sha(reference.with_name(name))
             for name in spec["equivalent_files"]}
    write(output / "trial.json", {"manifest": str(path), "manifest_sha256": sha(path),
                                 "numeric_file_equality": exact, "deadline_fallbacks": timeouts})
    try:
        verified = audit(path, sight | {"plant_execution": "SHARED_RK_STAGE_V3"}, "sight_nominal", None)
    except Exception:
        (output / "audit-error.txt").write_text(traceback.format_exc(), encoding="utf-8")
        verified = {"status": "AUDIT_FAILED", "wall_s": read(path)["elapsed_wall_s"]}
    write(output / "result.json", verified)


def main():
    if len(sys.argv) > 1 and sys.argv[1] == "component-worker":
        output, reference, number = sys.argv[2:]
        output, reference = Path(output), Path(reference)
        write(output / f"component-{number}.json",
              trial("shared", reference, output, inputs(reference), int(number)))
        return
    if len(sys.argv) > 1 and sys.argv[1] == "flight-worker":
        output, reference, protocol = map(Path, sys.argv[2:])
        fly(output, reference, read(protocol))
        return
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-root", required=True, type=Path)
    parser.add_argument("--flight-from", type=Path, help="Run both full flights after paired component acceptance")
    args = parser.parse_args()
    for name in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS"):
        if os.environ.get(name) != "1":
            parser.error(f"Set {name}=1 before running timing acceptance")

    spec = read(SPEC)
    for name, digest in spec["dependencies"].items():
        assert sha(ROOT / name) == digest, name
    reference, _ = frozen(spec["reference"])
    output = args.output_root.resolve() / ("throughput-" + uuid.uuid4().hex)
    output.mkdir(parents=True, exist_ok=False)
    protocol = output / "protocol.json"
    protocol.write_bytes(SPEC.read_bytes())
    write(output / "source.json", source_snapshot(ROOT, output / "source.zip"))
    print(json.dumps({"output": str(output)}), flush=True)

    if args.flight_from:
        evidence = args.flight_from.resolve()
        source_check(evidence)
        assert sha(evidence / "protocol.json") == sha(protocol)
        assert read(evidence / "result.json")["status"] == "EXACT_COMPONENT_SPEEDUP_PASS"
        baseline = evidence / "baseline-source"
        head = subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=baseline, text=True).strip()
        assert head == spec["baseline_commit"]
        assert not subprocess.check_output(["git", "status", "--porcelain"], cwd=baseline)
        flights = {}
        for mode in spec["flight_order"]:
            run_worker("flight-worker", baseline if mode == "baseline" else ROOT, output / mode,
                       reference, protocol)
            flights[mode] = read(output / mode / "trial.json") | read(output / mode / "result.json")
            print(json.dumps({"completed": mode, "wall_s": flights[mode]["wall_s"]}), flush=True)
        safe = all(item["status"] == "PASS" for item in flights.values())
        exact = all(all(item["numeric_file_equality"].values()) for item in flights.values())
        status = "FLIGHT_AUDIT_FAILED"
        if safe:
            status = "EXACT_FLIGHT_PAIR_PASS" if exact else "FLIGHT_SAFETY_PASS_TRACE_DIFFERS"
        result = {"status": status,
                  "flights": flights, "component_evidence_sha256": sha(evidence / "result.json")}
        if safe and exact:
            result["whole_flight_speedup"] = flights["baseline"]["wall_s"] / flights["candidate"]["wall_s"]
    else:
        baseline = output / "baseline-source"
        subprocess.run(["git", "worktree", "add", "--detach", str(baseline), spec["baseline_commit"]],
                       cwd=ROOT, check=True)
        data = []
        for number, mode in enumerate(spec["component_order"]):
            run_worker("component-worker", baseline if mode == "baseline" else ROOT, output,
                       reference, number)
            data.append(read(output / f"component-{number}.json") | {"source": mode})
        exact = len({item["state_and_imu_sha256"] for item in data}) == 1
        timings = {mode: statistics.median(item["us_per_rk4_imu_step"] for item in data
                                           if item["source"] == mode)
                   for mode in ("baseline", "candidate")}
        speedup = timings["baseline"] / timings["candidate"]
        passed = exact and speedup >= spec["required_candidate_component_speedup"]
        result = {"status": "EXACT_COMPONENT_SPEEDUP_PASS" if passed else "COMPONENT_ACCEPTANCE_FAIL",
                  "exact": exact, "measurements": data, "median_us_per_step": timings,
                  "median_speedup": speedup}

    source_check(output)
    write(output / "result.json", result)
    print(json.dumps({key: value for key, value in result.items() if key not in
                      {"flights", "measurements"}}), flush=True)


if __name__ == "__main__":
    main()
