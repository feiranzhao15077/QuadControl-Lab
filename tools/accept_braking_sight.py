"""M4 acceptance for screened depth execution and brake-distance visibility."""

import argparse
import csv
import hashlib
import json
import time
import traceback
import uuid
from pathlib import Path

import numpy as np

from navigation.benchmark import run_scenario
from navigation.braking_sight import BrakingSightMission
from navigation.continuous_curve import ROOT, SPEC as CURVE_SPEC
from navigation.full_mission import SupportPlaneFilteredDepth
from navigation.screened_depth import ScreenedDepth
from simulation.integrator import RungeKutta4Integrator
from simulation.runner import SimulationRunner, SimulationSpec
from simulation.scheduler import SchedulerHooks
from tools.accept_continuous_curve import audit_handoffs
from tools.accept_curve_coverage import write
from tools.accept_curve_flight import replay
from tools.accept_curve_forward import SPEC as FRONT_SPEC, audit_front, frozen
from tools.accept_rolling import read, rows, sha
from tools.accept_rolling_coverage import audit_physics, source_check
from visualization.journal import source_snapshot

SPEC = ROOT / "configs/autonomy/curve_braking_sight_v1.json"


def packet_replay(mission, path, stride):
    """Compare both sensor implementations on the same logged nominal pose inputs."""
    captures = {packet["sample_index"]: packet for packet in rows(path.with_name("depth.jsonl"))
                if packet["sequence"] % stride == 0 and packet["sample_index"] > 0}
    keys = ("px", "py", "pz", "vx", "vy", "vz", "qw", "qx", "qy", "qz", "wx", "wy", "wz")
    with path.with_name("samples.csv").open(newline="", encoding="utf-8") as stream:
        states = {int(row["state_index"]): np.array([float(row[k]) for k in keys])
                  for row in csv.DictReader(stream) if int(row["state_index"]) in captures}
    assert len(captures) == len(states)
    sensor_args = (mission.world, mission.protocol["sensor"],
                   mission.protocol["mission"]["support_plane_extension_min_m"])
    runner = SimulationRunner(integrator=RungeKutta4Integrator())
    sim = SimulationSpec(dt_physics_s=.001, dt_control_s=.001, dt_sensor_s=.001, duration_s=.001)
    held = object()
    timing = {"frozen": [], "screened": []}
    previous_digest = None
    for order in (("frozen", "screened"), ("screened", "frozen")) * 2:
        for mode in order:
            sensor = (SupportPlaneFilteredDepth if mode == "frozen" else ScreenedDepth)(*sensor_args)
            digest = hashlib.sha256()
            elapsed_ns = 0

            def observe(step, committed, _):
                nonlocal elapsed_ns
                start = time.perf_counter_ns()
                sample = sensor.sample(step, committed)
                elapsed_ns += time.perf_counter_ns() - start
                data = sample.document()
                for key in ("timestamp_s", "sample_index"):
                    data.pop(key)
                expected = {key: value for key, value in recorded.items()
                            if key not in ("timestamp_s", "sample_index")}
                assert data == expected, (mode, recorded["sequence"])
                digest.update(json.dumps([data, sensor.latest_audit["first_hit_ids"]],
                                         sort_keys=True).encode())

            hooks = SchedulerHooks(on_sensor_context=observe,
                                   on_dynamics=lambda step, vector, held: np.zeros_like(vector))
            for index, recorded in captures.items():
                sensor.count = recorded["sequence"]
                # The one-step replay binds the recorded pose to a sensor
                # boundary. Its output is used only for this component test.
                tuple(runner.iter_steps(spec=sim, initial_state=states[index], hooks=hooks,
                                        initial_plant_input=held))
            previous_digest = previous_digest or digest.hexdigest()
            assert previous_digest == digest.hexdigest()
            timing[mode].append(elapsed_ns / len(captures) / 1e6)
    return {"recorded_packets": len(captures), "packet_and_hit_id_digest": previous_digest,
            "milliseconds_per_packet": timing,
            "median_speedup": float(np.median(timing["frozen"])/np.median(timing["screened"]))}


def fly(spec, role, output):
    mission = BrakingSightMission(read(CURVE_SPEC), spec, role)
    folder = output / role
    folder.mkdir()
    try:
        run_scenario(mission.case["id"], estimated=True, mission=mission, output_root=folder,
                     measurement_noise=mission.protocol["measurement_noise"])
    except Exception:
        (folder / "flight-exception.txt").write_text(traceback.format_exc(), encoding="utf-8")
    path, = folder.glob("*/manifest.json")
    m = read(path)
    write(folder / "trial.json", {"role": role, "manifest": str(path), "physical_status": m["status"],
                                 "manifest_sha256": sha(path)})
    print(json.dumps({"role": role, "status": m["status"], "manifest": str(path)}), flush=True)
    return path


def audit(path, spec, role, fallback):
    m = read(path)
    p = m["known_map_protocol"]
    assert p["braking_sight"] == spec["sight"]
    assert p["depth_execution"] == "RANGE_AND_FORWARD_HALFSPACE_SCREEN_V1"
    assert p["plant_execution"] == spec.get("plant_execution", "COMPACT_STAGE_STATE_V2")
    assert m["dt_physics_s"] == .001
    assert m["observed_navigation"]["truth_geometry_input"] == "ABSENT_FROM_NAVIGATOR_INTERFACE"
    assert m["protocol"]["dt_inner_s"] == spec["sight"]["control_period_s"]
    physical = audit_physics(path)
    curves = replay(path)
    handoffs = audit_handoffs(path, {"settings": spec["curve_settings"]}, m)
    handoffs.pop("latest_replacement")
    front = audit_front(path, m, spec, role)
    gate_events = [e for e in rows(path.with_name("events.jsonl")) if e["kind"] == "front_depth_gate"]
    distances = [e["required_forward_m"] for e in gate_events if e["required_forward_m"] is not None]
    roll = m["observed_navigation"]["rolling"]
    assert roll["active_curve_splices"] == len(front["front_supported_active_commit_times_s"])
    if role == "sight_nominal":
        assert roll["active_curve_splices"] >= 1
    else:
        assert roll["active_curve_splices"] == 0
        assert front["outcomes"].get("UNOBSERVED_PROBE", 0) >= 1 and "STALE" not in front["outcomes"]
        assert m["state_sha256"] == fallback["state_sha256"]
        assert sha(path.with_name("samples.csv")) == fallback["samples_sha256"]
    return {"role": role, "status": "PASS", "manifest": str(path), "manifest_sha256": sha(path),
            "state_sha256": m["state_sha256"], "samples_sha256": m["samples_sha256"],
            "sample_count": m["sample_count"], "sim_s": m["mission_physical_final"]["time_s"],
            "wall_s": m["elapsed_wall_s"], "rtf": m["mission_physical_final"]["time_s"]/m["elapsed_wall_s"],
            "physical_audits": {name: item["status"] for name, item in physical.items()},
            "rolling": roll, "front": front, "handoffs": handoffs, "curve_proofs": curves,
            "required_sight_m": [min(distances), max(distances)],
            "minimum_clearance_lower_bound_m": m["continuous_audit"]["minimum_surface_clearance_lower_bound_m"]}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-root", required=True, type=Path)
    args = parser.parse_args()
    base = read(FRONT_SPEC)
    spec = {**base, **read(SPEC)}
    for relative, digest in spec["dependencies"].items():
        assert sha(ROOT / relative) == digest, f"Frozen dependency changed: {relative}"
    fallback = frozen(base["baselines"]["m2"])[1]
    recorded, _ = frozen(spec["component_replay"])
    output = args.output_root.resolve() / ("braking-sight-" + uuid.uuid4().hex)
    output.mkdir(parents=True, exist_ok=False)
    write(output / "protocol.json", spec)
    write(output / "source.json", source_snapshot(ROOT, output / "source.zip"))
    print(json.dumps({"output": str(output)}), flush=True)
    try:
        mission = BrakingSightMission(read(CURVE_SPEC), spec, "sight_nominal")
        performance = packet_replay(mission, recorded, spec["replay_stride"])
        write(output / "depth-timing.json", performance)
        print(json.dumps(performance), flush=True)
        results = []
        for role in spec["roles"]:
            path = fly(spec, role, output)
            try:
                result = audit(path, spec, role, fallback)
            except Exception:
                (output / role / "audit-error.txt").write_text(traceback.format_exc(), encoding="utf-8")
                result = {"role": role, "status": "FAIL", "manifest": str(path)}
            write(output / role / "result.json", result)
            results.append(result)
            print(json.dumps({"role": role, "status": result["status"]}), flush=True)
        source_check(output)
        passed = all(result["status"] == "PASS" for result in results)
        write(output / "result.json", {"status": "M4_SCREENED_DEPTH_BRAKING_SIGHT_PASS" if passed else "FAIL",
                                       "output": str(output), "depth_timing": performance, "results": results,
                                       "source_zip_sha256": sha(output / "source.zip"),
                                       "protocol_sha256": sha(output / "protocol.json")})
        return 0 if passed else 1
    except Exception:
        (output / "exception.txt").write_text(traceback.format_exc(), encoding="utf-8")
        raise


if __name__ == "__main__":
    raise SystemExit(main())
