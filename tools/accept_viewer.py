"""Run a real Unity Editor Play Mode / Python integration acceptance, in a new evidence folder."""

from __future__ import annotations

import argparse
import csv
import hashlib
import json
import math
import select
import socket
import subprocess
import threading
import time
import uuid
from pathlib import Path

import numpy as np

from visualization.__main__ import ViewerSession
from visualization.replay import load_scenes
from visualization.transport import DisplayServer

ROOT = Path(__file__).resolve().parents[1]


def compare(
    output: Path,
    source_csv: Path | None = None,
    complete_mission: bool = False,
    failed_mission: bool = False,
) -> dict:
    """Compare actual Unity transforms with native data and durable Python samples."""
    rows = [json.loads(line) for line in (output / "unity-samples.jsonl").read_text().splitlines()]
    journals = {}
    for path in (output / "runs").glob("*/samples.csv"):
        journals[path.parent.name] = {
            int(row["state_index"]): row for row in csv.DictReader(path.open())
        }
    max_position = max_attitude = max_time = 0.0
    matched_live = fixtures = 0
    navigation_rows = {}
    source_mode = "LIVE_TRUTH_BENCHMARK"
    source_hash = None
    scene = None
    max_world_error = 0.0
    world_frames = 0
    scenes = {}
    seen_scenes = set()
    observed_frames = 0
    forest_frames = 0
    forest_layer_modes = set()
    patrol_targets = set()
    patrol_phases = set()
    if source_csv is not None:
        source_hash = hashlib.sha256(source_csv.read_bytes()).hexdigest()
        with source_csv.open(encoding="utf-8") as stream:
            navigation_rows = {int(row["step_index"]) + 1: row for row in csv.DictReader(stream)}
        source_mode = (
            "ESTIMATED_NAVIGATION_REPLAY"
            if next(iter(navigation_rows.values()))["observation_source"] == "ESTIMATED"
            else "TRUTH_NAVIGATION_REPLAY"
        )
        if next(iter(navigation_rows.values())).get("world_sha256"):
            scenes = load_scenes(source_csv.parent)
            scene_raw = scenes[next(iter(navigation_rows.values()))["world_sha256"]]
            scene = json.loads(scene_raw)
            scene_sha = hashlib.sha256(scene_raw.encode()).hexdigest()
            source_mode = (
                "OBSERVED_MAP_"
                if scene["map_source"] == "SENSOR_OBSERVED_MAP_WITH_AUDIT_TRUTH"
                else "KNOWN_MAP_"
            ) + source_mode
    for row in rows:
        source = row["source"]
        p = source["position_enu_m"]
        if not source["position_valid"]:
            continue
        expected_p = [p[0], p[2], p[1]]
        max_position = max(
            max_position, float(np.linalg.norm(np.array(expected_p) - row["rendered_position"]))
        )
        w, x, y, z = source["attitude_wxyz"]
        expected_q = np.array([-x, -z, -y, w])
        actual_q = np.array(row["rendered_rotation"])
        expected_q /= np.linalg.norm(expected_q)
        actual_q /= np.linalg.norm(actual_q)
        # atan2 avoids acos cancellation around zero error, with quaternion sign invariance.
        delta = min(np.linalg.norm(expected_q - actual_q), np.linalg.norm(expected_q + actual_q))
        max_attitude = max(max_attitude, float(4 * math.asin(min(1, delta / 2))))
        if row["phase"] == "record-fixture":
            fixtures += 1
        navigation_frame = bool(navigation_rows and source.get("scenario_id"))
        live_frame = source["mode"] == "LIVE_TRUTH_BENCHMARK" and source["state_index"] > 0
        if live_frame or navigation_frame:
            original = (
                navigation_rows[source["state_index"]]
                if navigation_frame
                else journals[source["run_id"]][source["state_index"]]
            )
            time_key = "state_time_s" if navigation_frame else "sim_time_s"
            position_keys = (
                [f"position_{a}_world_m" for a in "xyz"] if navigation_frame else ("px", "py", "pz")
            )
            quaternion_keys = (
                [f"quaternion_{a}" for a in "wxyz"]
                if navigation_frame
                else ("qw", "qx", "qy", "qz")
            )
            max_time = max(max_time, abs(float(original[time_key]) - source["sim_time_s"]))
            if navigation_frame:
                assert source["source_sha256"] == source_hash
                for key in ("observation_source", "scenario_id", "mission_state"):
                    assert source[key] == original[key], key
                assert np.allclose(
                    source["reference_enu_m"],
                    [float(original[f"reference_position_{axis}_world_m"]) for axis in "xyz"],
                    rtol=0,
                    atol=1e-14,
                )
                if scene is not None:
                    scene_sha = original["world_sha256"]
                    scene_raw = scenes[scene_sha]
                    scene = json.loads(scene_raw)
                    seen_scenes.add(scene_sha)
                    assert source["world_sha256"] == original["world_sha256"] == scene_sha
                    assert source["world_json"] == scene_raw
                    assert row["world_sha256"] == scene_sha
                    visible = row.get("debug_visible", True)
                    assert len(row["world_boxes"]) == len(scene["obstacles"])
                    for actual, expected in zip(
                        row["world_boxes"], scene["obstacles"], strict=True
                    ):
                        assert actual["id"] == expected["id"]
                        if scene.get("forest"):
                            assert np.allclose(
                                actual["color_rgba"],
                                expected["color_rgb"] + [1.0],
                                rtol=0,
                                atol=1e-6,
                            )
                        for key, axis in (
                            ("min_unity_m", "min_enu_m"),
                            ("max_unity_m", "max_enu_m"),
                        ):
                            xyz = expected[axis]
                            max_world_error = max(
                                max_world_error,
                                float(
                                    np.max(np.abs(np.array(actual[key]) - [xyz[0], xyz[2], xyz[1]]))
                                ),
                            )
                    expected_path = scene["planned_path"] if visible else []
                    assert len(row["rendered_path"]) == len(expected_path)
                    for actual, expected in zip(row["rendered_path"], expected_path, strict=True):
                        xyz = expected["position_enu_m"]
                        max_world_error = max(
                            max_world_error,
                            float(
                                np.max(
                                    np.abs(
                                        np.array([actual[axis] for axis in "xyz"])
                                        - [xyz[0], xyz[2], xyz[1]]
                                    )
                                )
                            ),
                        )
                    world_frames += 1
                    expected_points = scene.get("observed_points", []) if visible else []
                    assert len(row.get("rendered_observed", [])) == len(expected_points)
                    for actual, expected in zip(
                        row.get("rendered_observed", []), expected_points, strict=True
                    ):
                        xyz = expected["position_enu_m"]
                        max_world_error = max(
                            max_world_error,
                            float(
                                np.max(
                                    np.abs(
                                        np.array([actual[axis] for axis in "xyz"])
                                        - [xyz[0], xyz[2], xyz[1]]
                                    )
                                )
                            ),
                        )
                    if expected_points:
                        observed_frames += 1
                    if scene.get("forest"):
                        actual = row["forest"]
                        meta = scene["forest"]
                        assert actual["tree_count"] == meta["tree_count"] == len(meta["tree_ids"])
                        assert actual["component_count"] == len(scene["obstacles"])
                        assert actual["component_count"] == len(meta["component_ids"])
                        assert len(set(meta["component_ids"])) == actual["component_count"]
                        for key, bounds_key in (
                            ("ground_min_unity_m", "bounds_min_enu_m"),
                            ("ground_max_unity_m", "bounds_max_enu_m"),
                        ):
                            bounds = scene[bounds_key]
                            assert np.allclose(actual[key], [bounds[0], 0, bounds[1]], atol=1e-6)
                        assert len(actual["clearing_centers"]) == 2
                        for center, meta_key in zip(
                            actual["clearing_centers"],
                            ("takeoff_center_enu_m", "landing_center_enu_m"),
                            strict=True,
                        ):
                            expected = meta[meta_key]
                            assert np.allclose(
                                [center[a] for a in "xyz"],
                                [expected[0], 0.004, expected[1]],
                                atol=1e-6,
                            )
                        forest_layer_modes.add(visible)
                        forest_frames += 1
                    if scene.get("patrol"):
                        expected = scene["patrol"]
                        actual = row["patrol"]
                        for key in (
                            "phase",
                            "target_id",
                            "target_index",
                            "inspections_completed",
                            "inspections_total",
                            "target_enu_m",
                        ):
                            assert actual[key] == expected[key], (key, actual, expected)
                        assert (
                            f"Patrol: {expected['phase']} / {expected['target_id']}"
                            in row["source_text"]
                        )
                        assert (
                            f"Inspections: {expected['inspections_completed']} / 3"
                            in row["source_text"]
                        )
                        patrol_targets.add(expected["target_id"])
                        patrol_phases.add(expected["phase"])
            assert np.allclose([float(original[k]) for k in position_keys], p, rtol=0, atol=1e-14)
            assert np.allclose(
                [float(original[k]) for k in quaternion_keys],
                source["attitude_wxyz"],
                rtol=0,
                atol=1e-14,
            )
            matched_live += 1
    assert fixtures == 501 and matched_live >= 10, (fixtures, matched_live)
    assert max_position <= 1e-4 and max_attitude <= 1e-3 and max_time <= 1e-6
    assert max_world_error <= 1e-5
    if scene is not None:
        assert world_frames >= 10
    if source_mode.startswith("OBSERVED_MAP"):
        assert observed_frames >= 10 and len(seen_scenes) >= 2
    if forest_frames:
        assert forest_layer_modes == {False, True}
    mission_states = sorted(
        {row["source"].get("mission_state", "") for row in rows if row["source"].get("scenario_id")}
    )
    if complete_mission:
        assert {"READY", "TAKEOFF", "HOVER", "NAVIGATE", "LAND", "COMPLETED"} <= set(mission_states)
    if failed_mission:
        assert {"READY", "TAKEOFF", "HOVER", "FAILED"} <= set(mission_states)
        assert "COMPLETED" not in mission_states
    verdict = json.loads((output / "unity-verdict.json").read_text())
    assert verdict["status"] == "PASS", verdict
    images = [
        output / f"{name}.png"
        for name in ("offline-initial", "offline-replay", "live-running", "live-disconnected")
    ]
    assert all(path.exists() and path.stat().st_size > 1000 for path in images), (
        "Screenshots missing"
    )
    if forest_frames:
        terminal_image = "forest-stopped" if failed_mission else "forest-completed"
        images += [
            output / f"{name}.png" for name in ("forest-flight", terminal_image, "forest-audit")
        ]
        assert all(p.exists() and p.stat().st_size > 1000 for p in images)
    if patrol_targets:
        assert patrol_targets == {"inspection-1", "inspection-2", "inspection-3", "home"}
        assert {
            "INSPECT",
            "INSPECTION_DWELL",
            "RETURN_HOME",
            "LANDING_HOME",
            "COMPLETE",
        } <= patrol_phases
        images += [output / f"patrol-{name}.png" for name in sorted(patrol_targets)]
        assert all(p.exists() and p.stat().st_size > 1000 for p in images)
    result = {
        "status": "PASS",
        "recorded_fixtures": fixtures,
        "live_samples_matched": matched_live,
        "source_mode": source_mode,
        "maximum_position_error_m": max_position,
        "maximum_attitude_error_rad": max_attitude,
        "maximum_time_error_s": max_time,
        "world_frames_matched": world_frames,
        "maximum_world_geometry_error_m": max_world_error,
        "world_scene_revisions_matched": len(seen_scenes),
        "observed_point_frames_matched": observed_frames,
        "forest_frames_matched": forest_frames,
        "forest_layer_modes_checked": sorted(forest_layer_modes),
        "displayed_mission_states": mission_states,
        "patrol_targets_checked": sorted(patrol_targets),
        "patrol_phases_checked": sorted(patrol_phases),
        "screenshots": [p.name for p in images],
    }
    (output / "comparison.json").write_text(json.dumps(result, indent=2) + "\n")
    return result


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--editor", type=Path, default=Path(r"E:\Unity\Editor\6000.3.15f1\Editor\Unity.exe")
    )
    parser.add_argument("--source", type=Path, help="Navigation trajectory.csv to replay")
    parser.add_argument(
        "--complete-mission",
        action="store_true",
        help="Observe source landing and completion in Unity",
    )
    parser.add_argument(
        "--failed-mission",
        action="store_true",
        help="Observe a recorded failed mission through its terminal held state",
    )
    parser.add_argument(
        "--video", action="store_true", help="Capture the actual rendered Game view"
    )
    args = parser.parse_args()
    terminal_mission = args.complete_mission or args.failed_mission
    if terminal_mission and args.source is None:
        parser.error("Terminal mission acceptance requires a recorded source")
    if args.complete_mission and args.failed_mission:
        parser.error("Select either completed or failed mission acceptance")
    output = ROOT / "results/autonomy" / ("unity-acceptance-" + uuid.uuid4().hex)
    output.mkdir(parents=True, exist_ok=False)
    print(json.dumps({"evidence": str(output)}), flush=True)
    server = DisplayServer(port=0)
    server.start()
    session = ViewerSession(
        argparse.Namespace(
            source=args.source,
            autoplay=False,
            output_root=output / "runs",
            duration=10,
            attitude_step=True,
            once=False,
        ),
        server,
    )
    if session.source is not None:
        session.args.duration = session.source.samples[-1].sim_time_s
        if terminal_mission:
            expected = "FAILED" if args.failed_mission else "COMPLETED"
            assert session.source.samples[-1].mission_state == expected
    errors = []

    def run_session():
        try:
            session.run()
        except KeyboardInterrupt:
            pass
        except Exception as error:
            errors.append(repr(error))

    worker = threading.Thread(target=run_session, daemon=True)
    worker.start()
    listener = socket.socket()
    listener.bind(("127.0.0.1", 0))
    listener.listen(1)
    listener.settimeout(0.2)
    relay_port = listener.getsockname()[1]
    stop = threading.Event()

    def relay():
        # Fault injection is outside the numerical code and production transport.
        client = upstream = None
        try:
            while not stop.is_set():
                try:
                    client, _ = listener.accept()
                    break
                except TimeoutError:
                    continue
            if client is None:
                return
            upstream = socket.create_connection(("127.0.0.1", server.port), timeout=2)
            client.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            upstream.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            while not stop.is_set() and not (output / "disconnect.request").exists():
                ready, _, _ = select.select([client, upstream], [], [], 0.01)
                for source in ready:
                    data = source.recv(65536)
                    if not data:
                        return
                    if source is upstream and (output / "stall.request").exists():
                        continue
                    (client if source is upstream else upstream).sendall(data)
        except OSError as error:
            if not stop.is_set():
                errors.append(repr(error))
        finally:
            if client is not None:
                client.close()
            if upstream is not None:
                upstream.close()

    relay_worker = threading.Thread(target=relay, daemon=True)
    relay_worker.start()
    startup = subprocess.STARTUPINFO()
    startup.dwFlags |= subprocess.STARTF_USESHOWWINDOW
    startup.wShowWindow = subprocess.SW_HIDE
    command = [
        str(args.editor),
        "-projectPath",
        str(ROOT / "unity/QuadControlViewer"),
        "-executeMethod",
        "QuadControl.Viewer.Editor.ViewerAcceptance.Run",
        "-quadAcceptance",
        str(output),
        "-quadPort",
        str(relay_port),
        "-logFile",
        str(output / "editor.log"),
    ]
    if args.video:
        command.append("-quadVideo")
    if args.source is not None:
        command.append("-quadNavigation")
        if args.complete_mission:
            command.append("-quadCompleteMission")
        if args.failed_mission:
            command.append("-quadFailedMission")
        if session.source.samples[0].observation_source == "ESTIMATED":
            command.append("-quadEstimated")
        if session.source.samples[0].world_sha256:
            command.append("-quadKnownMap")
    (output / "launch.json").write_text(json.dumps({"command": command}, indent=2))
    process = None
    try:
        process = subprocess.Popen(command, startupinfo=startup)
        deadline = time.monotonic() + (540 if terminal_mission else 180)
        while process.poll() is None:
            if time.monotonic() > deadline:
                # Only the exact process created above belongs to this acceptance.
                process.terminate()
                raise TimeoutError("Owned Unity acceptance process timed out")
            time.sleep(0.2)
        assert process.returncode == 0, (
            f"Unity exit {process.returncode}; see {output / 'editor.log'}"
        )
    finally:
        stop.set()
        session.stop.set()
        worker.join(5)
        relay_worker.join(2)
        listener.close()
        server.close()
        (output / "orchestration.json").write_text(
            json.dumps(
                {
                    "errors": errors,
                    "session_stopped": not worker.is_alive(),
                    "relay_stopped": not relay_worker.is_alive(),
                },
                indent=2,
            )
        )
    assert not errors, errors
    print(
        json.dumps(compare(output, args.source, args.complete_mission, args.failed_mission)),
        flush=True,
    )


if __name__ == "__main__":
    main()
