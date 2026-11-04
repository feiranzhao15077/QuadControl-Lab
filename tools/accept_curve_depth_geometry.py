"""Replay both depth cameras and pair complete M4 flights after exact replay."""

import argparse
import csv
import hashlib
import json
import os
import subprocess
import time
import traceback
import uuid
from pathlib import Path
from unittest.mock import patch

import numpy as np

from navigation import depth
from navigation.continuous_curve import ROOT, SPEC as CURVE_SPEC
from navigation.runtime_curve import ScreenedPlanningSightMission
from simulation.integrator import RungeKutta4Integrator
from simulation.runner import SimulationRunner, SimulationSpec
from simulation.scheduler import SchedulerHooks
from tools.accept_braking_sight import SPEC as SIGHT_SPEC
from tools.accept_curve_coverage import write
from tools.accept_curve_forward import SPEC as FRONT_SPEC, frozen
from tools.accept_curve_throughput import flight_pair
from tools.accept_rolling import read, rows, sha
from tools.accept_rolling_coverage import source_check
from tools.audit_curve_timing import distribution
from visualization.journal import source_snapshot

SPEC = ROOT / "configs/autonomy/curve_depth_geometry_v2.json"
MODES = ("baseline", "candidate")


def corpus(reference):
    scan = list(zip(rows(reference.with_name("depth.jsonl")),
                    rows(reference.with_name("depth-audit.jsonl")), strict=True))
    front = list(rows(reference.with_name("front-depth.jsonl")))
    indices = {packet["sample_index"] for packet, _ in scan}
    indices.update(item["packet"]["sample_index"] for item in front)
    fields = ("px", "py", "pz", "vx", "vy", "vz", "qw", "qx", "qy", "qz", "wx", "wy", "wz")
    with reference.with_name("samples.csv").open(newline="", encoding="utf-8") as stream:
        states = {index: np.array([float(row[key]) for key in fields])
                  for row in csv.DictReader(stream)
                  if (index := int(row["state_index"])) in indices}
    initial, = [audit for packet, audit in scan if packet["sample_index"] == 0]
    scenario = read(reference)["scenario"]
    states[0] = np.array([*initial["truth_origin_enu_m"], *scenario["initial_velocity_mps"],
                          1., 0., 0., 0., 0., 0., 0.])
    assert states.keys() == indices
    return {"scan": scan, "front": [(item["packet"], item) for item in front]}, states


def exact(value, expected):
    # The JSON spelling also distinguishes signed zero in recorded ranges.
    return json.dumps(value, sort_keys=True) == json.dumps(expected, sort_keys=True)


def camera_replay(kind, samples, states, solvers, log):
    sight = read(FRONT_SPEC) | read(SIGHT_SPEC)
    missions = {mode: ScreenedPlanningSightMission(read(CURVE_SPEC), sight, "sight_nominal")
                for mode in MODES}
    cameras = {mode: mission.depth_sensor if kind == "scan" else mission.front_camera
               for mode, mission in missions.items()}
    runner = SimulationRunner(integrator=RungeKutta4Integrator())
    step_spec = SimulationSpec(dt_physics_s=.001, dt_sensor_s=.001, dt_control_s=.001,
                               duration_s=.001)
    held = object()
    timings = {mode: [] for mode in MODES}
    digest = hashlib.sha256()

    def observe(step, committed, _):
        identities = {}
        for mode in MODES if ordinal % 2 == 0 else MODES[::-1]:
            camera = cameras[mode]
            if kind == "scan":
                camera.count = recorded["sequence"]
            with patch.object(depth, "clipped_minimum_radius", solvers[mode]):
                started = time.perf_counter_ns()
                sample = camera.sample(step, committed)
                timings[mode].append((time.perf_counter_ns() - started) / 1e9)
            packet = sample.document()
            # Each replay uses a scheduler-issued initial state. Restore the
            # archived capture identity for comparison of the packet document.
            packet.update(timestamp_s=recorded["timestamp_s"], sample_index=recorded["sample_index"])
            assert exact(packet, recorded), (kind, mode, recorded["sequence"])
            if kind == "scan":
                assert camera.latest_audit["frame_sequence"] == audit["frame_sequence"]
                assert exact(camera.latest_audit["truth_origin_enu_m"], audit["truth_origin_enu_m"])
                hits = camera.latest_audit["first_hit_ids"]
                assert hits == audit["first_hit_ids"]
            else:
                assert exact(camera.last_ideal.ranges_m.tolist(), audit["ideal_ranges_audit_only_m"])
                assert exact(camera.last_ideal.free_radius_m.tolist(), audit["ideal_free_radius_audit_only_m"])
                hits = camera.sensor.latest_audit["first_hit_ids"]
            identities[mode] = hits
        assert identities["baseline"] == identities["candidate"], (kind, recorded["sequence"])
        digest.update(json.dumps([recorded, identities["candidate"]], sort_keys=True).encode())
        log.write(json.dumps({"camera": kind, "sequence": recorded["sequence"],
                              **{mode: timings[mode][-1] for mode in MODES}}) + "\n")

    hooks = SchedulerHooks(on_sensor_context=observe,
                           on_dynamics=lambda step, vector, held: np.zeros_like(vector))
    for ordinal, (recorded, audit) in enumerate(samples):
        tuple(runner.iter_steps(spec=step_spec, initial_state=states[recorded["sample_index"]],
                                hooks=hooks, initial_plant_input=held))
    return {"frames": len(samples), "ray_count": sum(len(p["ranges_m"]) for p, _ in samples),
            "packet_and_hit_sha256": digest.hexdigest(),
            "wall_s": {mode: distribution(timings[mode]) for mode in MODES},
            "total_s": {mode: sum(timings[mode]) for mode in MODES}}


def replay(output, reference, spec):
    archived = subprocess.check_output(["git", "show", f'{spec["baseline_commit"]}:navigation/beam_volume.py'],
                                       cwd=ROOT)
    assert hashlib.sha256(archived).hexdigest() == spec["baseline_beam_git_sha256"]
    baseline_module = output / "baseline_beam.py"
    baseline_module.write_bytes(archived)
    namespace = {}
    exec(compile(archived, str(baseline_module), "exec"), namespace)
    solvers = {"baseline": namespace["clipped_minimum_radius"], "candidate": depth.clipped_minimum_radius}
    captures, states = corpus(reference)
    with (output / "frame-timings.jsonl").open("x", encoding="utf-8") as log:
        cameras = {kind: camera_replay(kind, samples, states, solvers, log)
                   for kind, samples in captures.items()}
    totals = {mode: sum(camera["total_s"][mode] for camera in cameras.values()) for mode in MODES}
    speedup = totals["baseline"] / totals["candidate"]
    passed = speedup >= spec["required_combined_speedup"] and all(
        camera["wall_s"]["candidate"]["p50"] < camera["wall_s"]["baseline"]["p50"]
        for camera in cameras.values()
    )
    return {"status": "EXACT_DEPTH_REPLAY_SPEEDUP_PASS" if passed else "EXACT_DEPTH_REPLAY_NO_SPEEDUP",
            "cameras": cameras, "combined_speedup": speedup}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-root", required=True, type=Path)
    parser.add_argument("--flight-from", type=Path)
    args = parser.parse_args()
    for name in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS"):
        if os.environ.get(name) != "1":
            parser.error(f"Set {name}=1 before running timing acceptance")
    spec = read(SPEC)
    for name, digest in spec["dependencies"].items():
        assert sha(ROOT / name) == digest, name
    reference, _ = frozen(spec["reference"])
    for name, digest in spec["reference_file_sha256"].items():
        assert sha(reference.with_name(name)) == digest, name
    output = args.output_root.resolve() / ("depth-geometry-" + uuid.uuid4().hex)
    output.mkdir(parents=True, exist_ok=False)
    protocol = output / "protocol.json"
    protocol.write_bytes(SPEC.read_bytes())
    write(output / "source.json", source_snapshot(ROOT, output / "source.zip"))
    print(json.dumps({"output": str(output)}), flush=True)
    try:
        if args.flight_from:
            evidence = args.flight_from.resolve()
            source_check(evidence)
            assert sha(evidence / "protocol.json") == sha(protocol)
            assert read(evidence / "result.json")["status"] == "EXACT_DEPTH_REPLAY_SPEEDUP_PASS"
            baseline = output / "baseline-source"
            subprocess.run(["git", "worktree", "add", "--detach", str(baseline), spec["baseline_commit"]],
                           cwd=ROOT, check=True)
            result = flight_pair(output, reference, spec, baseline)
            result["depth_evidence_sha256"] = sha(evidence / "result.json")
        else:
            result = replay(output, reference, spec)
        source_check(output)
        write(output / "result.json", result)
        print(json.dumps({key: value for key, value in result.items() if key != "flights"}), flush=True)
    except Exception:
        (output / "acceptance-error.txt").write_text(traceback.format_exc(), encoding="utf-8")
        raise


if __name__ == "__main__":
    main()
