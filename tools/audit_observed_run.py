"""Reconstruct every occupied voxel from recorded ranges and accepted pose only."""

from __future__ import annotations

import hashlib
import json
from pathlib import Path

import numpy as np

from core.contracts.depth_measurement import calibration, view_rotation
from core.state import rotation_from_quaternion


def audit(manifest_path: Path):
    manifest_sha = hashlib.sha256(manifest_path.read_bytes()).hexdigest()
    prior = manifest_path.parent / "observed-map-audit.json"
    if prior.exists():
        result = json.loads(prior.read_text())
        assert result["source_manifest_sha256"] == manifest_sha
        return result
    manifest = json.loads(manifest_path.read_text())
    folder = manifest_path.parent
    protocol = manifest["observed_map_protocol"]
    rays = calibration(protocol["sensor"])[-1]
    packets = {
        p["sequence"]: p for p in map(json.loads, (folder / "depth.jsonl").read_text().splitlines())
    }
    cells = set()
    updates = 0
    rejection = None
    source = manifest["observation_source"]
    for line in (folder / "events.jsonl").read_text().splitlines():
        event = json.loads(line)
        if event["kind"] == "observed_navigation_rejected":
            rejection = event
        if event["kind"] != "depth_map_update":
            continue
        packet = packets[event["frame_sequence"]]
        assert event["localization_source"] == source
        assert event["pose_timestamp_s"] == event["time_s"] == packet["timestamp_s"]
        assert packet["sample_index"] == round(packet["timestamp_s"] / manifest["dt_physics_s"])
        assert (
            not {"truth_origin_enu_m", "first_hit_ids", "obstacles", "position_enu_m"}
            & packet.keys()
        )
        rotation = rotation_from_quaternion(np.array(event["attitude_used_wxyz"])) @ view_rotation(
            packet["view_index"], packet.get("scan_roll_rad", 0.0)
        )
        hit = np.array(packet["hit_mask"], dtype=bool)
        points = (
            np.array(event["position_used_enu_m"])
            + (rays[hit] * np.array(packet["ranges_m"])[hit, None]) @ rotation.T
        )
        measured = {
            tuple(map(int, np.floor(point / protocol["mapping"]["voxel_m"]))) for point in points
        }
        new = measured - cells
        assert new == {tuple(item) for item in event["new_voxels"]}
        cells.update(new)
        updates += 1
    assert len(cells) == manifest["observed_navigation"]["observed_voxels"]
    assert updates == manifest["observed_navigation"]["depth_frames"]
    if manifest["observation_source"] == "ESTIMATED":
        assert set(manifest["accepted_controller_sources"]) == {"ESTIMATED"}
    if rejection:
        assert manifest["sample_count"] == rejection["step_index"]
        with (folder / "controls.jsonl").open() as stream:
            assert all(json.loads(line)["time_s"] < rejection["time_s"] for line in stream)
    else:
        assert updates == len(packets)
    assert manifest["continuous_audit"]["interval_count"] == manifest["sample_count"]
    assert manifest["continuous_audit"]["collision_count"] == 0
    result = {
        "source_manifest_sha256": manifest_sha,
        "status": "PASS",
        "map_updates_reconstructed": updates,
        "occupied_voxels_reconstructed": len(cells),
        "localization_source": source,
        "no_truth_geometry_in_packets": True,
        "no_next_plant_commit_after_rejection": bool(rejection),
        "rejection": rejection,
    }
    with (folder / "observed-map-audit.json").open("x") as stream:
        json.dump(result, stream, indent=2)
    return result
