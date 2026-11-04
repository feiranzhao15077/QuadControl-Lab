"""Replay the actual active-curve proposal sweep and validate a live candidate."""

import argparse
import copy
import hashlib
import json
import os
import subprocess
import time
import traceback
import uuid
from pathlib import Path
from unittest.mock import patch

import navigation.continuous_curve as continuous
from core.state import QuadState
from navigation.runtime_curve import PreparedCurve, ScreenedPlanningSightMission
from navigation.screened_observed_map import ScreenedObservedMap
from simulation.clock import SimulationStep
from tools.accept_braking_sight import SPEC as SIGHT_SPEC
from tools.accept_curve_coverage import write
from tools.accept_curve_forward import SPEC as FRONT_SPEC, frozen
from tools.accept_curve_throughput import fly
from tools.accept_rolling import read, rows, sha
from tools.accept_rolling_coverage import source_check
from tools.audit_curve_timing import distribution
from tools.replay_curve_latency import snapshot, timeout_event
from visualization.journal import source_snapshot

ROOT = continuous.ROOT
SPEC = ROOT / "configs/autonomy/curve_deadline_margin_v2.json"
MODES = ("baseline", "candidate")


def capture(entry):
    path = Path(entry["manifest"])
    assert sha(path) == entry["manifest_sha256"]

    def choose(event):
        if abs(event["time_s"] - entry["time_s"]) > 1e-10:
            return False
        if entry["kind"] == "timeout":
            return timeout_event(event)
        return event["kind"] == "curve_plan_committed" and "prior_certificate_sha256" in event

    item = snapshot(path, choose)
    event = item.event
    step = SimulationStep(round(event["time_s"] * 1000), event["time_s"], .001)
    state = QuadState.from_vector(next(row["estimate_state"]
                                      for row in rows(path.with_name("estimation.jsonl"))
                                      if row["sample_index"] == step.step_index))
    p = item.prior
    previous = PreparedCurve(p["start_s"], p["duration_s"], p["controls_enu_m"])
    return item, step, state, previous


def measured_proposal(captured, map_class, offline_budget):
    item, step, state, previous = captured
    n = ScreenedPlanningSightMission(read(continuous.SPEC), read(FRONT_SPEC) | read(SIGHT_SPEC),
                                    "sight_nominal").navigator
    n.map = map_class(item.map_settings)
    n.map.__dict__.update(vars(copy.deepcopy(item.space)))
    n.visits = dict(item.visits)
    n.last_depth_time = item.event["latest_depth_time_s"]
    n.executed_reference_length = item.event["budget_before_m"]
    n.protocol["planner"] = item.planner | {"timeout_s": offline_budget}
    ref = previous.evaluate(step.time_s)
    n.event = lambda event: None
    committed = []
    n._commit_active_curve = lambda *args: committed.append(args)
    elapsed = {}

    def timed(name, fn):
        def wrapped(*args, **kwargs):
            started = time.perf_counter()
            result = fn(*args, **kwargs)
            elapsed[name] = time.perf_counter() - started
            return result
        return wrapped

    with (patch.object(continuous, "plan_path", timed("route_s", continuous.plan_path)),
          patch.object(continuous, "certify_family", timed("certificate_s", continuous.certify_family))):
        started = time.perf_counter()
        result = continuous.ContinuousCurveNavigator._extend_curve(n, step, state, previous, ref,
                                                                    item.prior, started)
        elapsed["total_s"] = time.perf_counter() - started
    assert result == "ACCEPTED", result
    elapsed["proposal_and_gates_s"] = elapsed["total_s"] - elapsed["route_s"] - elapsed["certificate_s"]
    args, = committed
    path, _, proof, charge, budget, prefix, old_charge, decision = args[3:-1]
    assert proof["controls_enu_m"] == item.event["proof"]["controls_enu_m"]
    assert decision["position_error_m"] == item.event["position_error_m"]
    assert decision["velocity_error_mps"] == item.event["velocity_error_mps"]
    if item.event["proof"]["accepted"]:
        assert proof["certificate_sha256"] == item.event["proof"]["certificate_sha256"]
    return (path, {k: v for k, v in proof.items() if k != "wall_s"},
            charge, budget, prefix, old_charge), elapsed


def replay(output, spec):
    old = subprocess.check_output(["git", "show",
                                  f'{spec["source_baseline"]}:navigation/screened_observed_map.py'],
                                 cwd=ROOT)
    assert hashlib.sha256(old).hexdigest() == spec["baseline_map_git_sha256"]
    path = output / "baseline_map.py"
    path.write_bytes(old)
    namespace = {}
    exec(compile(old, str(path), "exec"), namespace)
    classes = {"baseline": namespace["ScreenedObservedMap"], "candidate": ScreenedObservedMap}
    cases = []
    for entry in spec["nodes"]:
        item = capture(entry)
        timings = {mode: [] for mode in MODES}
        reference = None
        for index in range(spec["rounds_per_node"]):
            for mode in MODES if index % 2 == 0 else MODES[::-1]:
                identity, elapsed = measured_proposal(item, classes[mode], spec["offline_deadline_s"])
                if reference is None:
                    reference = identity
                assert reference == identity
                timings[mode].append(elapsed)
        cases.append({**entry, "certificate_sha256": reference[1]["certificate_sha256"],
                      "checked_cells": reference[1]["checked_cells"], "timings": timings})
    timings = {mode: {key: distribution([row[key] for case in cases for row in case["timings"][mode]])
                      for key in cases[0]["timings"][mode][0]} for mode in MODES}
    speedup = timings["baseline"]["total_s"]["p95"] / timings["candidate"]["total_s"]["p95"]
    status = "EXACT_REPLAY_SPEEDUP_PASS" if speedup >= spec["required_p95_speedup"] else "EXACT_REPLAY_SLOW"
    return {"status": status, "scope": "OFFLINE_COLD_MAP_EXCLUDES_FRONT_DEPTH_GATE",
            "p95_speedup": speedup, "timings": timings, "cases": cases}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-root", type=Path, required=True)
    parser.add_argument("--flight-from", type=Path)
    args = parser.parse_args()
    for name in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS"):
        if os.environ.get(name) != "1":
            parser.error(f"Set {name}=1 before running timing acceptance")
    spec = read(SPEC)
    for name, digest in spec["dependencies"].items():
        assert sha(ROOT / name) == digest, name
    reference, _ = frozen(spec["reference"])
    output = args.output_root.resolve() / ("deadline-margin-" + uuid.uuid4().hex)
    output.mkdir(parents=True, exist_ok=False)
    (output / "protocol.json").write_bytes(SPEC.read_bytes())
    write(output / "source.json", source_snapshot(ROOT, output / "source.zip"))
    print(json.dumps({"output": str(output)}), flush=True)
    try:
        if args.flight_from:
            evidence = args.flight_from.resolve()
            source_check(evidence)
            assert sha(evidence / "protocol.json") == sha(output / "protocol.json")
            assert read(evidence / "result.json")["status"] == "EXACT_REPLAY_SPEEDUP_PASS"
            folder = output / "flight"
            fly(folder, reference, spec)
            result = read(folder / "result.json") | read(folder / "trial.json")
            result["replay_sha256"] = sha(evidence / "result.json")
        else:
            result = replay(output, spec)
        source_check(output)
        write(output / "result.json", result)
        print(json.dumps({key: result[key] for key in ("status", "p95_speedup", "timings", "rtf")
                          if key in result}), flush=True)
    except Exception:
        (output / "acceptance-error.txt").write_text(traceback.format_exc(), encoding="utf-8")
        raise


if __name__ == "__main__":
    main()
