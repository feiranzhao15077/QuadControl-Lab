"""Paired read-only planner replay and one full screened-planning flight."""

import argparse
import copy
import json
import os
import time
import traceback
import uuid
from pathlib import Path

from navigation.benchmark import run_scenario
from navigation.continuous_curve import ROOT, SPEC as CURVE_SPEC
from navigation.runtime_curve import ScreenedPlanningSightMission
from navigation.screened_observed_map import ScreenedObservedMap
from tools.accept_braking_sight import SPEC as SIGHT_SPEC, audit
from tools.accept_curve_coverage import write
from tools.accept_curve_forward import SPEC as FRONT_SPEC, frozen
from tools.accept_rolling import read, rows, sha
from tools.accept_rolling_coverage import source_check
from tools.audit_curve_timing import distribution
from tools.replay_curve_latency import run_components, snapshot, timeout_event
from visualization.journal import source_snapshot

SPEC = ROOT / "configs/autonomy/curve_screened_planner_v2.json"


def compare_proposal(entry, rounds):
    path, _ = frozen(entry["source"]) if entry["kind"] == "commit" else source_record(entry)
    def choose(event):
        if abs(event["time_s"] - entry["time_s"]) > 1e-10:
            return False
        if entry["kind"] == "timeout":
            return timeout_event(event)
        return (event["kind"] == "curve_plan_committed"
                and "prior_certificate_sha256" in event)

    item = snapshot(path, choose)
    timings = {"legacy": [], "screened": []}
    reference = None
    for pair in range(rounds):
        order = ("legacy", "screened") if pair % 2 == 0 else ("screened", "legacy")
        for mode in order:
            original = copy.deepcopy(item.space)
            if mode == "screened":
                space = ScreenedObservedMap(item.map_settings)
                space.__dict__.update(vars(original))
            else:
                space = original
            start = time.perf_counter()
            route, proof = run_components(item, space)
            elapsed = time.perf_counter() - start
            search_s = route.pop("elapsed_wall_s")
            proof_s = proof.pop("wall_s")
            assert proof["accepted"], proof["reason"]
            if reference is None:
                reference = (route, proof)
            assert reference == (route, proof)
            timings[mode].append({"total_s": elapsed, "route_s": search_s, "certificate_s": proof_s})
    assert reference is not None
    route, proof = reference
    if entry["kind"] == "commit":
        assert proof["certificate_sha256"] == item.event["proof"]["certificate_sha256"]
    return {"id": entry["id"], "recorded_time_s": entry["time_s"], "recorded_kind": entry["kind"],
            "source_manifest": str(path), "source_manifest_sha256": sha(path),
            "certificate_sha256": proof["certificate_sha256"],
            "checked_cells": proof["checked_cells"], "expanded": route["expanded"],
            "lattice_path_enu_m": route["lattice_path_enu_m"], "timings": timings}


def source_record(entry):
    path = Path(entry["source"]["manifest"])
    assert sha(path) == entry["source"]["manifest_sha256"]
    m = read(path)
    assert m["status"] == "COMPLETED"
    return path, m


def replay(output, spec):
    cases = [compare_proposal(entry, spec["rounds_per_case"]) for entry in spec["proposals"]]
    summary = {mode: {
        key: distribution([row[key] for case in cases for row in case["timings"][mode]])
        for key in ("total_s", "route_s", "certificate_s")
    } for mode in ("legacy", "screened")}
    report = {"status": "EXACT_PROPOSAL_REPLAY_PASS", "protocol_sha256": sha(output / "protocol.json"),
              "cases": cases, "timing": summary}
    write(output / "result.json", report)
    print(json.dumps({"status": report["status"], "timing": summary}), flush=True)


def fly(output, spec, evidence):
    prior = evidence.resolve() / "result.json"
    measured = read(prior)
    assert measured["status"] == "EXACT_PROPOSAL_REPLAY_PASS"
    assert measured["protocol_sha256"] == sha(output / "protocol.json")
    legacy = measured["timing"]["legacy"]["total_s"]
    screened = measured["timing"]["screened"]["total_s"]
    assert all(screened[key] < legacy[key] for key in ("p95", "p99")), "Planning tail did not improve"
    # Bind the flight to the exact source that produced the paired replay.
    source_check(prior.parent)
    sight = {**read(FRONT_SPEC), **read(SIGHT_SPEC)}
    mission = ScreenedPlanningSightMission(read(CURVE_SPEC), sight, "sight_nominal")
    try:
        run_scenario(mission.case["id"], estimated=True, mission=mission, output_root=output / "flight",
                     measurement_noise=mission.protocol["measurement_noise"])
    except Exception:
        (output / "flight-exception.txt").write_text(traceback.format_exc(), encoding="utf-8")
    path, = (output / "flight").glob("*/manifest.json")
    m = read(path)
    assert m["known_map_protocol"]["map_execution"] == "SCREENED_OBSERVATION_QUERIES_V2"
    source_check(output)
    verified = audit(path, {**sight, "plant_execution": "SHARED_RK_STAGE_V3"}, "sight_nominal", None)
    events = list(rows(path.with_name("events.jsonl")))
    deadline_fallbacks = [e for e in events if timeout_event(e)
                         or e.get("outcome") == "ACTIVE_CURVE_TIMEOUT_KEEP_PRIOR"]
    reference, _ = frozen(spec["proposals"][0]["source"])
    equal = {name: sha(path.with_name(name)) == sha(reference.with_name(name))
             for name in spec["equivalent_files"]}
    result = {"status": "CLOSED_LOOP_EXACT_PASS" if all(equal.values()) else "FLIGHT_SAFETY_PASS_TRACE_DIFFERS",
              "output": str(output), "source_commit": read(output / "source.json")["base_commit"],
              "source_zip_sha256": sha(output / "source.zip"), "protocol_sha256": sha(output / "protocol.json"),
              "proposal_evidence": str(prior), "proposal_evidence_sha256": sha(prior),
              "numeric_file_equality": equal, "deadline_fallbacks": deadline_fallbacks,
              "flight": verified}
    write(output / "result.json", result)
    print(json.dumps({"status": result["status"], "rtf": verified["rtf"],
                      "active_splices": verified["rolling"]["active_curve_splices"],
                      "deadline_fallbacks": len(deadline_fallbacks)}), flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-root", type=Path, required=True)
    parser.add_argument("--flight-from", type=Path, help="Use an already verified proposal replay directory")
    args = parser.parse_args()
    for key in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS"):
        if os.environ.get(key) != "1":
            parser.error(f"Set {key}=1 for the serial measurements")
    spec = read(SPEC)
    for relative, digest in spec["dependencies"].items():
        assert sha(ROOT / relative) == digest, relative
    label = "screened-planner-flight-" if args.flight_from else "screened-planner-replay-"
    output = args.output_root.resolve() / (label + uuid.uuid4().hex)
    output.mkdir(parents=True, exist_ok=False)
    (output / "protocol.json").write_bytes(SPEC.read_bytes())
    write(output / "source.json", source_snapshot(ROOT, output / "source.zip"))
    print(json.dumps({"output": str(output)}), flush=True)
    try:
        if args.flight_from:
            fly(output, spec, args.flight_from)
        else:
            replay(output, spec)
            source_check(output)
    except Exception:
        (output / "acceptance-error.txt").write_text(traceback.format_exc(), encoding="utf-8")
        raise


if __name__ == "__main__":
    main()
