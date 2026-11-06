"""Exact paired replay of complete L1 scan and independent front-depth streams."""

import argparse
import hashlib
import json
import os
import time
import traceback
import uuid
from pathlib import Path

import numpy as np

from navigation.curve_viewer_runtime import ViewerRunwayMission
from navigation.prepared_depth import PreparedScreenedDepth
from simulation.integrator import RungeKutta4Integrator
from simulation.runner import SimulationRunner, SimulationSpec
from simulation.scheduler import SchedulerHooks
from tools.accept_curve_coverage import write
from tools.accept_curve_depth_geometry import corpus, exact
from tools.accept_rolling import read, sha
from tools.accept_rolling_coverage import source_check
from tools.audit_curve_timing import distribution
from visualization.journal import source_snapshot

ROOT = Path(__file__).resolve().parents[1]
SPEC = ROOT / "configs/autonomy/curve_depth_geometry_prepare_v1.json"
MODES = ("baseline", "candidate")


def make_mission(mode):
    folder = ROOT / "configs/autonomy"
    tier = read(folder / "curve_speed_100_sparse_original_start_v1.json")
    mission = ViewerRunwayMission(
        tier,
        tier["tasks"][0],
        read(folder / "phase2_truth_navigation.json"),
        read(folder / "continuous_curve_v1.json"),
        read(folder / "curve_forward_v1.json") | read(folder / "curve_braking_sight_v1.json"),
    )
    if mode == "candidate":
        extension = mission.protocol["mission"]["support_plane_extension_min_m"]
        mission.depth_sensor = PreparedScreenedDepth(
            mission.world, mission.protocol["sensor"], extension
        )
        mission.front_camera.sensor = PreparedScreenedDepth(
            mission.world, mission.front_camera.config, extension
        )
    return mission


def camera_replay(kind, samples, states, log):
    missions = {mode: make_mission(mode) for mode in MODES}
    cameras = {
        mode: mission.depth_sensor if kind == "scan" else mission.front_camera
        for mode, mission in missions.items()
    }
    runner = SimulationRunner(integrator=RungeKutta4Integrator())
    step_spec = SimulationSpec(
        dt_physics_s=0.001, dt_sensor_s=0.001, dt_control_s=0.001, duration_s=0.001
    )
    held = object()
    timings = {mode: [] for mode in MODES}
    digest = hashlib.sha256()

    def observe(step, committed, _):
        identities = {}
        for mode in MODES if ordinal % 2 == 0 else MODES[::-1]:
            camera = cameras[mode]
            if kind == "scan":
                camera.count = recorded["sequence"]
            started = time.perf_counter_ns()
            sample = camera.sample(step, committed)
            timings[mode].append((time.perf_counter_ns() - started) / 1e9)
            packet = sample.document()
            # Each replay uses a scheduler-issued initial state. Restore the
            # archived capture identity for comparison of the packet document.
            packet.update(
                timestamp_s=recorded["timestamp_s"], sample_index=recorded["sample_index"]
            )
            assert exact(packet, recorded), (kind, mode, recorded["sequence"])
            if kind == "scan":
                assert camera.latest_audit["frame_sequence"] == audit["frame_sequence"]
                assert exact(camera.latest_audit["truth_origin_enu_m"], audit["truth_origin_enu_m"])
                hits = camera.latest_audit["first_hit_ids"]
                assert hits == audit["first_hit_ids"]
            else:
                assert exact(
                    camera.last_ideal.ranges_m.tolist(), audit["ideal_ranges_audit_only_m"]
                )
                assert exact(
                    camera.last_ideal.free_radius_m.tolist(),
                    audit["ideal_free_radius_audit_only_m"],
                )
                hits = camera.sensor.latest_audit["first_hit_ids"]
            identities[mode] = hits
        assert identities["baseline"] == identities["candidate"], (kind, recorded["sequence"])
        digest.update(json.dumps([recorded, identities["candidate"]], sort_keys=True).encode())
        log.write(
            json.dumps(
                {
                    "camera": kind,
                    "sequence": recorded["sequence"],
                    **{mode: timings[mode][-1] for mode in MODES},
                }
            )
            + "\n"
        )

    hooks = SchedulerHooks(
        on_sensor_context=observe, on_dynamics=lambda step, vector, held: np.zeros_like(vector)
    )
    for ordinal, (recorded, audit) in enumerate(samples):  # noqa: B007 - callback closes over both
        tuple(
            runner.iter_steps(
                spec=step_spec,
                initial_state=states[recorded["sample_index"]],
                hooks=hooks,
                initial_plant_input=held,
            )
        )
    return {
        "frames": len(samples),
        "ray_count": sum(len(p["ranges_m"]) for p, _ in samples),
        "packet_and_hit_sha256": digest.hexdigest(),
        "wall_s": {mode: distribution(timings[mode]) for mode in MODES},
        "total_s": {mode: sum(timings[mode]) for mode in MODES},
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-root", required=True, type=Path)
    args = parser.parse_args()
    for key in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS"):
        assert os.environ.get(key) == "1", key
    spec = read(SPEC)
    for name, digest in spec["dependencies"].items():
        assert sha(ROOT / name) == digest, name
    reference = Path(spec["reference"]["path"])
    assert sha(reference) == spec["reference"]["sha256"]
    for name, digest in spec["reference_files"].items():
        assert sha(reference.with_name(name)) == digest, name
    output = args.output_root / ("depth-batch-" + uuid.uuid4().hex)
    output.mkdir(parents=True, exist_ok=False)
    (output / "protocol.json").write_bytes(SPEC.read_bytes())
    write(output / "source.json", source_snapshot(ROOT, output / "source.zip"))
    print(output, flush=True)
    try:
        captures, states = corpus(reference)
        with (output / "frame-timings.jsonl").open("x", encoding="utf-8") as log:
            cameras = {}
            for kind, frames in captures.items():
                cameras[kind] = camera_replay(kind, frames, states, log)
                print(kind, cameras[kind], flush=True)
        totals = {
            mode: sum(camera["total_s"][mode] for camera in cameras.values()) for mode in MODES
        }
        speedup = totals["baseline"] / totals["candidate"]
        passed = speedup >= spec["minimum_speedup"] and all(
            camera["wall_s"]["candidate"]["p50"] < camera["wall_s"]["baseline"]["p50"]
            for camera in cameras.values()
        )
        source_check(output)
        write(
            output / "result.json",
            {
                "status": "EXACT_REPLAY_PASS" if passed else "EXACT_NO_SPEEDUP_GATE",
                "cameras": cameras,
                "combined_speedup": speedup,
                "combined_total_s": totals,
            },
        )
        print("speedup", speedup, "passed", passed, flush=True)
    except BaseException:
        (output / "error.txt").write_text(traceback.format_exc(), encoding="utf-8")
        raise


if __name__ == "__main__":
    main()
