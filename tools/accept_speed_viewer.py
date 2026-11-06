"""Actual Editor acceptance of the original-start L1 near-1 m/s preset."""

import argparse
from bisect import bisect_right
import math
import os
from pathlib import Path
import subprocess
import threading
import traceback
import uuid

import numpy as np

from navigation.continuous_curve import SPEC as CONTINUOUS
from tools.accept_curve_coverage import write
from tools.accept_curve_forward import SPEC as FRONT
from tools.accept_braking_sight import SPEC as SIGHT
from tools.accept_curve_speed import audit as audit_flight
from tools.accept_curve_viewer import samples, source_pose, unity_vector
from tools.accept_rolling import read, rows, sha
from tools.accept_rolling_coverage import source_check
from visualization.__main__ import ROOT, ViewerSession
from visualization.journal import source_snapshot
from visualization.transport import DisplayServer

SPEC = ROOT / "configs/autonomy/curve_speed_100_viewer_v7.json"
TIER = ROOT / "configs/autonomy/curve_speed_100_sparse_original_start_v1.json"


def run_editor(output, spec, editor):
    prepared = spec.get("state_imu_execution")
    if prepared:
        from navigation.prepared_imu import MODEL
        assert prepared == MODEL
    beam = spec.get("beam_clip_execution")
    if beam:
        from navigation.reused_beam import MODEL as BEAM_MODEL
        assert beam == BEAM_MODEL and prepared
    angular = spec.get("angular_solve_execution")
    if angular:
        from simulation.dynamics.admitted_inertia import MODEL as ANGULAR_MODEL
        assert angular == ANGULAR_MODEL and beam and prepared
    server = DisplayServer(port=0)
    server.start()
    session = ViewerSession(argparse.Namespace(
        source=None, live_mission="forest_l1_medium", curve_speed_100=True, autoplay=False,
        prepared_state_imu=bool(prepared),
        reuse_depth_crosses=bool(beam),
        prepared_inertia=bool(angular),
        async_rolling=bool(spec.get("async_rolling")),
        output_root=output / "runs", duration=10, attitude_step=False, once=False,
    ), server)
    errors = []

    def work():
        try:
            session.run()
        except KeyboardInterrupt:
            pass
        except Exception:
            errors.append(traceback.format_exc())

    worker = threading.Thread(target=work, daemon=True)
    worker.start()
    command = [str(editor), "-projectPath", str(ROOT / "unity/QuadControlViewer"), "-executeMethod",
               "QuadControl.Viewer.Editor.ViewerSpeedAcceptance.Run", "-quadLiveAcceptance", str(output),
               "-quadLivePort", str(server.port), "-logFile", str(output / "editor.log")]
    env = dict(os.environ)
    for key in ("SSL_CERT_FILE", "__CONDA_OPENSSL_CERT_FILE_SET"):
        env.pop(key, None)
    startup = subprocess.STARTUPINFO()
    startup.dwFlags |= subprocess.STARTF_USESHOWWINDOW
    startup.wShowWindow = 0
    process = None
    try:
        process = subprocess.Popen(command, env=env, startupinfo=startup)
        process.wait(timeout=spec["editor_wall_timeout_s"])
        assert process.returncode == 0, f"Editor exit {process.returncode}"
    finally:
        if process is not None and process.poll() is None:
            process.terminate()
            process.wait(timeout=10)
        session.stop.set()
        worker.join(10)
        server.close()
        write(output / "orchestration.json", dict(errors=errors, stopped=not worker.is_alive(),
                                                  editor_exit=process.returncode if process else None))
    assert not errors and not worker.is_alive(), errors


def planned_reference(event, limits):
    if event["kind"] == "curve_plan_committed":
        from navigation.curve_certificate import CurveSegment
        proof = event["proof"]
        curve = CurveSegment(proof["start_s"], proof["duration_s"], proof["controls_enu_m"])
        return curve, proof["certificate_sha256"]
    from navigation.reference import Segment
    start, end = np.array(event["start_enu_m"]), np.array(event["target_enu_m"])
    distance = float(np.linalg.norm(end - start))
    duration = max(1., 1.875 * distance / limits["speed_mps"],
                   math.sqrt((10 / math.sqrt(3)) * distance / limits["acceleration_mps2"]),
                   (60 * distance / limits["jerk_mps3"]) ** (1 / 3))
    duration = math.ceil(duration / .05) * .05
    return Segment(event["time_s"], duration, start, end, "NAVIGATE"), ""


def audit(output, spec):
    verdict = read(output / "unity-live-verdict.json")
    assert verdict["status"] == "PASS" and not verdict["errors"]
    journals = [(p, read(p)) for p in (output / "runs").glob("*/manifest.json")]
    assert sorted(item["status"] for p, item in journals) == ["COMPLETED", "RESET_ABORTED"]
    committed, complete = {}, None
    for path, run in journals:
        physical, = (path.parent / "flight").glob("*/manifest.json")
        assert run["curve_speed_100"] and run["rolling_curve"] and not run["rolling_straight"]
        assert run.get("async_rolling", False) == bool(spec.get("async_rolling"))
        assert run["simulation_clock_authority"] == "FORMAL_PYTHON_PLANT"
        assert sha(path.with_name("samples.csv")) == sha(physical.with_name("samples.csv"))
        committed[run["run_id"]] = samples(physical.with_name("samples.csv"))
        if run["status"] == "COMPLETED":
            complete, physical_path = run, physical
        else:
            assert read(physical)["status"] == "INTERRUPTED"
    assert complete is not None
    tier = read(TIER)
    if spec.get("async_rolling"):
        from navigation.async_curve_worker import MODEL as ASYNC_MODEL
        from tools.audit_async_curve import audit as audit_async

        entry = spec["async_protocol"]
        async_path = ROOT / entry["path"]
        assert sha(async_path) == entry["sha256"]
        async_spec = read(async_path)
        record = read(physical_path)["known_map_protocol"]["async_planning"]
        assert record == {
            "model": ASYNC_MODEL, "settings": async_spec["settings"], "role": "nominal"
        }
        sight = read(FRONT) | read(SIGHT)
        sight["front"]["camera"]["range_m"] = tier["runway"]["sensor_range_m"]
        physical_report = audit_async(physical_path, async_spec, "nominal", sight)
        assert spec["require_physical_equivalence"] is False
        assert spec["equivalent_numeric_files"] == []
    else:
        physical_report = audit_flight(
            physical_path, tier, tier["tasks"][0], read(CONTINUOUS), read(FRONT) | read(SIGHT)
        )
    if spec.get("rigid_body_execution"):
        assert read(physical_path)["rigid_body_execution"] == spec["rigid_body_execution"]
    if spec.get("state_imu_execution"):
        assert read(physical_path)["state_imu_execution"] == spec["state_imu_execution"]
    if spec.get("beam_clip_execution"):
        assert read(physical_path)["beam_clip_execution"] == spec["beam_clip_execution"]
    if spec.get("angular_solve_execution"):
        assert read(physical_path)["angular_solve_execution"] == spec["angular_solve_execution"]
    baseline = Path(spec["baseline"]["manifest"])
    assert sha(baseline) == spec["baseline"]["manifest_sha256"]
    if spec.get("require_physical_equivalence", True):
        assert sha(physical_path.with_name("samples.csv")) == sha(baseline.with_name("samples.csv"))
    numeric_equality = {}
    for name in spec.get("equivalent_numeric_files", []):
        numeric_equality[name] = sha(physical_path.with_name(name)) == sha(baseline.with_name(name))
        assert numeric_equality[name], name
    events = list(rows(physical_path.with_name("events.jsonl")))
    plans = {e["time_s"]: (e, *planned_reference(e, tier["runway"]["entry_reference_limits"]))
             for e in events if e["kind"] in ("curve_plan_committed", "certified_local_plan")}
    starts = sorted(plans)
    curves = sorted(t for t in starts if plans[t][0]["kind"] == "curve_plan_committed")
    seen, count, max_position, max_line = set(), 0, 0., 0.
    first_frame, last_frame = None, None
    for frame in rows(output / "unity-live-samples.jsonl"):
        pose, attitude, dt = source_pose(frame, committed[frame["run_id"]][frame["state_index"]])
        assert dt <= 1e-12 and frame["reference_speed_mps"] == 1.
        assert frame["tree_count"] == 7 and frame["observation_source"] == "ESTIMATED"
        max_position = max(max_position, float(np.linalg.norm(
            unity_vector(frame["rendered_position"]) - pose[[0, 2, 1]])))
        expected = np.array([-attitude[1], -attitude[3], -attitude[2], attitude[0]])
        actual = unity_vector(frame["rendered_rotation"], "xyzw")
        assert min(np.linalg.norm(actual - expected), np.linalg.norm(actual + expected)) <= 1e-4
        count += 1
        if frame["run_id"] != complete["run_id"]:
            continue
        first_frame = frame["unity_frame_count"] if first_frame is None else first_frame
        last_frame = frame["unity_frame_count"]
        cutoff = frame["sim_time_s"] - .001 + 1e-10
        assert frame["curve_commits"] == bisect_right(curves, cutoff)
        assert frame["straight_commits"] == 0 and frame["following"]
        selected = frame.get("selected_reference") or {}
        points = selected.get("points_enu_m") or []
        assert len(frame["rendered_reference"]) * 3 == len(points)
        if not points:
            continue
        start = starts[bisect_right(starts, cutoff) - 1]
        event, curve, identity = plans[start]
        assert abs(selected["start_s"] - start) <= 1e-12
        assert abs(selected["duration_s"] - curve.duration_s) <= 1e-12
        assert (selected["certificate_sha256"] or "") == identity
        expected_points = np.array([curve.evaluate(start + curve.duration_s * i / 24).position_ref_world_m
                                    for i in range(25)])
        assert np.max(np.abs(np.array(points).reshape(-1, 3) - expected_points)) <= 1e-10
        rendered = np.array([unity_vector(vertex) for vertex in frame["rendered_reference"]])
        max_line = max(max_line, float(np.max(np.abs(rendered - expected_points[:, [0, 2, 1]]))))
        if identity:
            seen.add(identity)
    assert count >= spec["minimum_display_samples"] and last_frame > first_frame
    assert len(seen) == spec.get("expected_curve_certificates", 2)
    assert max_position <= 1e-4 and max_line <= 1e-4
    return dict(status="PASS", physical=physical_report, unity=verdict, display_samples=count,
                numeric_file_equality=numeric_equality,
                maximum_position_error_m=max_position, maximum_reference_vertex_error_m=max_line,
                physical_samples=read(physical_path)["sample_count"],
                identical_physical_samples=read(physical_path)["sample_count"]
                if spec.get("require_physical_equivalence", True) else None,
                displayed_curve_certificates=sorted(seen),
                screenshots={p.name: sha(p) for p in output.glob("*.png")})


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-root", required=True, type=Path)
    parser.add_argument("--editor", type=Path, default=Path("E:/Unity/Editor/6000.3.15f1/Editor/Unity.exe"))
    parser.add_argument("--audit-only", type=Path)
    parser.add_argument("--spec", type=Path, default=SPEC)
    args = parser.parse_args()
    spec = read(args.audit_only / "protocol.json" if args.audit_only else args.spec)
    output = args.audit_only or args.output_root / ("speed-viewer-" + uuid.uuid4().hex)
    if not args.audit_only:
        for name in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS"):
            assert os.environ.get(name) == "1"
        output.mkdir(parents=True)
        (output / "protocol.json").write_bytes(args.spec.read_bytes())
        write(output / "source.json", source_snapshot(ROOT, output / "source.zip"))
    print(output, flush=True)
    try:
        if not args.audit_only:
            run_editor(output, spec, args.editor)
            source_check(output)
        report = audit(output, spec)
    except BaseException:
        write(output / "result.json", dict(status="FAIL"))
        (output / ("audit-error-" + uuid.uuid4().hex + ".txt")).write_text(traceback.format_exc(), encoding="utf-8")
        raise
    write(output / ("reaudit-result.json" if args.audit_only else "result.json"), report)
    print(report["status"], flush=True)


if __name__ == "__main__":
    main()
