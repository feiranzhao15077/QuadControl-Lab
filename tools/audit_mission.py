"""Independent recorded-packet, state-transition and physical-response checks."""

import hashlib
import json
from pathlib import Path

import numpy as np

from core.contracts.depth_measurement import calibration, view_rotation
from core.state import rotation_from_quaternion
from navigation.mission import MissionCoordinator, StopSegment


def audit(path: Path):
    prior = path.parent / "mission-audit.json"
    if prior.exists():
        result = json.loads(prior.read_text())
        assert result["source_manifest_sha256"] == hashlib.sha256(path.read_bytes()).hexdigest()
        return result
    m = json.loads(path.read_text())
    folder = path.parent
    p = m["mission_protocol"]
    mission = m["observed_navigation"]["mission"]
    events = [json.loads(line) for line in (folder / "events.jsonl").read_text().splitlines()]
    controls = [json.loads(line) for line in (folder / "controls.jsonl").read_text().splitlines()]
    packets = {
        r["sequence"]: r for r in map(json.loads, (folder / "depth.jsonl").read_text().splitlines())
    }
    source = m["observation_source"]
    rays = calibration(p["sensor"])[-1]
    cells = set()
    updates = 0
    for event in events:
        if event["kind"] != "depth_map_update":
            continue
        packet = packets[event["frame_sequence"]]
        assert event["localization_source"] == source
        assert event["pose_timestamp_s"] == event["time_s"] == packet["timestamp_s"]
        assert packet["sample_index"] == round(event["time_s"] / 0.001)
        assert packet["source"] == p["sensor"]["source"]
        assert not {"truth_origin_enu_m", "first_hit_ids", "obstacles"} & packet.keys()
        r = rotation_from_quaternion(np.array(event["attitude_used_wxyz"])) @ view_rotation(
            packet["view_index"], packet.get("scan_roll_rad", 0.0)
        )
        pattern = p["sensor"].get("scan_roll_pattern_deg", [0.0])
        assert packet["view_index"] == packet["sequence"] % 6
        assert (
            abs(
                packet.get("scan_roll_rad", 0.0)
                - np.deg2rad(pattern[(packet["sequence"] // 6) % len(pattern)])
            )
            < 1e-12
        )
        hits = np.array(packet["hit_mask"], dtype=bool)
        points = (
            np.array(event["position_used_enu_m"])
            + (rays[hits] * np.array(packet["ranges_m"])[hits, None]) @ r.T
        )
        measured = {tuple(map(int, np.floor(point / p["mapping"]["voxel_m"]))) for point in points}
        assert measured - cells == {tuple(cell) for cell in event["new_voxels"]}
        cells.update(measured)
        updates += 1
    assert len(cells) == m["observed_navigation"]["observed_voxels"]
    assert updates == m["observed_navigation"]["depth_frames"]
    state = "READY"
    for event in mission["transitions"]:
        assert event["from"] == state and event["to"] in MissionCoordinator.ALLOWED[state]
        state = event["to"]
    assert state == mission["state"]
    continuous = m["continuous_audit"]
    assert continuous["interval_count"] == m["sample_count"]
    assert continuous["collision_count"] == continuous["clearance_violations"] == 0
    assert continuous["minimum_surface_clearance_lower_bound_m"] >= p["minimum_surface_clearance_m"]
    assert all(row["source"] == source for row in controls)
    if source == "ESTIMATED":
        assert set(m["accepted_controller_sources"]) == {"ESTIMATED"}
        assert (
            m["covariance_minimum_eigenvalue"]
            >= m["estimated_protocol"]["estimator"]["minimum_covariance_eigenvalue"]
        )
        for key, value in m["estimation_metrics"].items():
            assert value <= m["estimated_protocol"]["gates"][key] + 1e-10, (key, value)
    failure = mission["fault"]
    observed_states = {"READY", *(row["to"] for row in mission["transitions"])}
    response = None
    if not failure:
        assert m["status"] == "COMPLETED" and m["completed_landing"]
        assert observed_states == {
            "READY",
            "TAKEOFF",
            "HOVER",
            "REPLAN",
            "NAVIGATE",
            "LAND",
            "COMPLETED",
        }
        assert [c["phase"] for c in mission["vertical_corridors"]] == ["TAKEOFF", "LAND"]
        assert all(
            c["accepted"] and c["wall_s"] <= p["planner"]["timeout_s"]
            for c in mission["vertical_corridors"]
        )
        assert m["disarmed_at_s"] is not None
        assert np.linalg.norm(m["final_state"][3:6]) <= 0.05
        physical = m["mission_physical_final"]
        assert physical["maximum_rotor_speed_radps"] < 1.0
        assert physical["contact_pad_count"] >= 2
        response = "LANDING_CONTACT_AND_MOTOR_STOP"
    else:
        assert state == "FAILED" and m["status"] == "FAILED"
        assert "COMPLETED" not in observed_states
        response = failure["policy"]
        heartbeats = [e for e in events if e["kind"] == "mission_command_heartbeat"]
        if failure["reason"] == "COMMAND_LEASE_EXPIRED":
            last = max(e["time_s"] for e in heartbeats if e["time_s"] <= failure["time_s"])
            assert (
                p["mission"]["command_timeout_s"]
                < failure["time_s"] - last
                <= p["mission"]["command_timeout_s"] + 0.011
            )
        if response == "CERTIFIED_STOP_HOVER_THEN_TERMINATE":
            settings = p["mission"]
            stop = StopSegment(
                failure["time_s"],
                settings["stop_duration_s"],
                np.array(failure["stop_control_points_enu_m"]),
            )
            assert stop.inside_certificate(
                np.array(failure["certificate_start_enu_m"]),
                np.array(failure["certificate_end_enu_m"]),
            )
            assert continuous["braking_displacement_m"] <= settings["stop_distance_m"]
            assert continuous["stop_dwell_completed_at_s"] is not None
            assert (
                continuous["stop_dwell_completed_at_s"] - failure["time_s"]
                <= settings["stop_deadline_s"]
            )
            assert (
                failure["hover_verified_at_s"]
                >= failure["time_s"] + settings["stop_duration_s"] + settings["stop_hold_s"] - 1e-9
            )
            assert np.linalg.norm(m["final_state"][3:6]) <= settings["stop_speed_mps"]
            # Fault flights are still subject to the unchanged physical envelope.
            for key, value in m["metrics"].items():
                if key in m["protocol"]["gates"]:
                    assert value <= m["protocol"]["gates"][key] + 1e-10, (key, value)
        else:
            assert response == "TERMINATE_BEFORE_NEXT_COMMIT"
            assert m["sample_count"] == failure["step_index"]
            assert all(row["time_s"] < failure["time_s"] for row in controls)
            if failure["reason"] == "CONTROL_SATURATION":
                assert failure["context"]["outer_flags"]
                assert (
                    failure["context"]["duration_s"] <= p["mission"]["saturation_deadline_s"] + 0.01
                )
            if "stale" in failure["reason"]:
                assert failure["context"]["observed_timestamp_s"] < failure["time_s"]
    result = {
        "status": "PASS",
        "source_manifest_sha256": hashlib.sha256(path.read_bytes()).hexdigest(),
        "source": source,
        "response": response,
        "states": sorted(observed_states),
        "map_updates_reconstructed": updates,
        "occupied_voxels_reconstructed": len(cells),
        "continuous_interval_count": continuous["interval_count"],
        "minimum_clearance_m": continuous["minimum_surface_clearance_lower_bound_m"],
        "stop_displacement_m": continuous.get("braking_displacement_m"),
        "stop_dwell_completed_at_s": continuous.get("stop_dwell_completed_at_s"),
        "no_truth_geometry_in_packets": True,
    }
    with (folder / "mission-audit.json").open("x") as stream:
        json.dump(result, stream, indent=2)
    return result
