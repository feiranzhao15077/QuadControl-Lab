"""Compare outward lattice turn targets in the same L1 observation replay."""

import argparse
from copy import copy
from functools import partial
from pathlib import Path
import time
import uuid

import numpy as np

from navigation.curve_certificate import certify_family
from navigation.curve_runway_limited import split_runway_proof
from navigation.planner import PlanningRejected, plan_path
from tools.accept_curve_coverage import write
from tools.accept_rolling import read, sha
from tools.accept_curve_speed import verify_runway_spans
from tools.audit_curve_certificate import verify
from tools.screen_sparse_speed import CONTINUOUS, OPEN, replay, screen_turn

# East of the recorded return, on the same 0.5 m lattice. Route selection
# below sees occupancy and depth evidence from replay only.
TARGETS = [(x, y, 2.5) for x in (3., 3.5, 4., 4.5)
           for y in (-1.5, -1., -.5, 0.) if (x, y) != (3., 0.)]


def split_proof(space, curve, *, stop_s, limits, depth, timeout_s, split_depth):
    if split_depth == 0:
        return certify_family(space, curve, stop_s=stop_s, limits=limits, depth=depth, timeout_s=timeout_s)
    motion = certify_family(space, curve, stop_s=stop_s, limits=limits, depth=depth, timeout_s=0.)
    if motion["reason"] == "DYNAMIC_BOUND":
        return motion
    return split_runway_proof(space, curve, stop_s, limits, depth, split_depth,
                              time.perf_counter() + timeout_s - motion["wall_s"])


def screen_outer(space, latest, step, runway, reference, protocol, tier, continuous, front, launch,
                 *, split_depth):
    if launch is None or launch["outcome"] != "FULL_VOLUME_COVERED":
        return [{"outcome": "LAUNCH_NOT_COVERED"}]
    scratch = copy(space)
    scratch.certified_capsules = [*space.certified_capsules, (runway.start_m, runway.end_m)]
    goal = protocol["reachable"][0]["goal_m"]
    result = []
    for xyz in TARGETS:
        target = np.array(xyz)
        builder = partial(split_proof, split_depth=split_depth)
        auditor = partial(verify_runway_spans, depth=split_depth, require_axis=False) if split_depth else verify
        row = screen_turn(scratch, latest, step, runway, reference, target, protocol, tier, continuous, front,
                          proof_builder=builder, proof_audit=auditor)
        result.append(row)
        if row["outcome"] != "FULL_VOLUME_COVERED":
            continue
        recovery = copy(scratch)
        recovery.certified_capsules = scratch.certified_capsules.copy()
        controls = np.asarray(row["proof"]["controls_enu_m"])
        row["chord_covered"], row["chord_cells"] = recovery.certify(
            controls[0], controls[-1], protocol["navigation"]["certificate_subdivision_depth"],
        )
        settings = protocol["planner"]
        try:
            path = plan_path(recovery, target, goal, settings)["points_enu_m"]
        except PlanningRejected as error:
            row["recovery"] = {"outcome": error.reason}
            continue
        started = time.perf_counter()
        outcomes = []
        for a, b in zip(path, path[1:]):
            if time.perf_counter() - started >= settings["timeout_s"]:
                break
            accepted, cells = recovery.certify(a, b, protocol["navigation"]["certificate_subdivision_depth"])
            outcomes.append({"accepted": accepted, "cells": cells})
            if not accepted:
                break
        covered = len(outcomes) == len(path) - 1 and all(item["accepted"] for item in outcomes)
        row["recovery"] = {"outcome": "FULL_VOLUME_COVERED" if covered else "RECOVERY_NOT_COVERED",
                           "path_enu_m": path, "segments": outcomes}
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("manifest", type=Path)
    parser.add_argument("--output-root", required=True, type=Path)
    parser.add_argument("--split-depth", type=int, choices=(0, 1, 2, 3), default=0)
    args = parser.parse_args()
    out = args.output_root / ("l1-six-outer-turn-" + uuid.uuid4().hex)
    out.mkdir(parents=True)
    print(out, flush=True)
    inputs = [args.manifest, OPEN, CONTINUOUS, Path(__file__),
              Path(__file__).with_name("screen_sparse_speed.py")]
    inputs.extend(args.manifest.with_name(name) for name in
                  ("estimation.jsonl", "events.jsonl", "front-depth.jsonl"))
    write(out / "inputs.json", {str(path): sha(path) for path in inputs})
    for source in inputs[3:5]:
        (out / source.name).write_bytes(source.read_bytes())
    result = replay(args.manifest, read(OPEN), read(CONTINUOUS)["settings"],
                    turn_screen=partial(screen_outer, split_depth=args.split_depth))
    result["split_depth"] = args.split_depth
    write(out / "result.json", result)


if __name__ == "__main__":
    main()
