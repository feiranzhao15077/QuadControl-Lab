"""Independently rebuild logged cone-cover proofs from depth packets and poses."""

import hashlib
import json
import math
from pathlib import Path

import numpy as np

from core.contracts.depth_measurement import view_rotation
from core.state import rotation_from_quaternion


def audit(path):
    path = Path(path)
    m = json.loads(path.read_text())
    p = m["known_map_protocol"]
    sensor = p["sensor"]
    packets = {
        r["sequence"]: r
        for r in map(json.loads, path.with_name("depth.jsonl").read_text().splitlines())
    }
    scans = {}
    initial_center = None
    latest = {}
    accepted = []
    checked = 0
    first_motion = None
    for line in path.with_name("events.jsonl").read_text().splitlines():
        e = json.loads(line)
        if e["kind"] == "depth_map_update":
            d = packets[e["frame_sequence"]]
            assert e["localization_source"] == "ESTIMATED"
            scans[(d["view_index"], d.get("scan_roll_rad", 0.0))] = (d, e)
            latest[d["view_index"]] = (d, e)
            if d["sequence"] == 0:
                assert e["time_s"] == 0.0
                initial_center = np.array(e["position_used_enu_m"])
        if e["kind"] == "mission_transition" and e["to"] == "TAKEOFF":
            first_motion = e["time_s"]
            assert accepted and accepted[-1]["time_s"] == first_motion
        if e["kind"] != "bootstrap_certificate":
            continue
        checked += 1
        assert e["model"] == "POSE_BOUNDED_SIX_CONE_V1"
        assert e["source"] == "ESTIMATED" and 0 <= e["wall_s"] <= 2.0
        assert e["frame_sequences"] == [d["sequence"] for d, v in scans.values()]
        full = len(latest) == 6 and len(scans) == 24 and all((i, 0.0) in scans for i in range(6))
        if not full:
            assert not e["accepted"] and e["reason"] == "INCOMPLETE_SCAN"
            continue
        first_packet, first = latest[0]
        camera = view_rotation(0, first_packet.get("scan_roll_rad", 0.0))
        reference = (
            rotation_from_quaternion(np.array(first["attitude_used_wxyz"])) @ camera @ camera.T
        )
        center = np.array(first["position_used_enu_m"])
        chosen = [scans[(i, 0.0)] for i in range(6)]
        span = max(
            float(np.linalg.norm(np.array(v["position_used_enu_m"]) - center)) for d, v in chosen
        )
        angular = max(
            math.acos(
                float(
                    np.clip(
                        (
                            np.trace(
                                reference.T
                                @ (
                                    rotation_from_quaternion(np.array(v["attitude_used_wxyz"]))
                                    @ view_rotation(d["view_index"])
                                    @ view_rotation(d["view_index"]).T
                                )
                            )
                            - 1
                        )
                        / 2,
                        -1,
                        1,
                    )
                )
            )
            for d, v in chosen
        )
        assert initial_center is not None
        shift = float(np.linalg.norm(center - initial_center))
        inner = p["body_envelope_radius_m"] - sensor["position_budget_m"] - shift
        assert np.array_equal(initial_center, np.array(e["initial_prior_center_enu_m"]))
        assert abs(shift - e["prior_center_shift_m"]) < 1e-13
        assert abs(inner - e["inner_prior_radius_m"]) < 1e-13
        if inner <= span + sensor["position_budget_m"]:
            assert not e["accepted"] and e["reason"] == "UNCERTAINTY_OUTSIDE_CONE_INSET"
            continue
        tangent = min(
            math.tan(math.radians(sensor[k]) / 2)
            for k in ("horizontal_fov_deg", "vertical_fov_deg")
        )
        inset = math.asin((tangent - 1) / math.sqrt(3 * (1 + tangent * tangent)))
        allowed = min(math.radians(12), inset)
        required = (
            math.asin((span + sensor["position_budget_m"]) / inner)
            + angular
            + math.radians(sensor["attitude_budget_deg"])
        )
        margin = sensor["position_budget_m"] + 2 * sensor["range_m"] * math.sin(
            math.radians(sensor["attitude_budget_deg"]) / 2
        )
        radius = min(
            p["navigation"]["bootstrap_radius_cap_m"],
            min(min(d["free_radius_m"]) for d, v in scans.values()) - margin - span,
        )
        assert np.allclose(center, e["center_enu_m"], atol=1e-14, rtol=0)
        assert abs(span - e["origin_spread_m"]) < 1e-13
        assert abs(math.degrees(angular) - e["attitude_spread_deg"]) < 1e-9
        assert abs(math.degrees(required) - e["required_angle_deg"]) < 1e-9
        assert abs(math.degrees(allowed) - e["angular_limit_deg"]) < 1e-10
        assert e["position_budget_m"] == sensor["position_budget_m"] == 0.05
        assert e["attitude_budget_deg"] == sensor["attitude_budget_deg"] == 1.0
        assert e["zero_roll_sequences"] == [d["sequence"] for d, v in chosen]
        needed = sum(
            p[k]
            for k in (
                "body_envelope_radius_m",
                "minimum_surface_clearance_m",
                "tracking_budget_m",
                "braking_reserve_m",
            )
        )
        admissible = required < allowed - 1e-10 and radius >= needed
        assert e["accepted"] == admissible
        if admissible:
            assert abs(e["radius_m"] - radius) < 1e-12
            accepted.append(e)
    if m["status"] == "COMPLETED":
        assert first_motion is not None and len(accepted) == 1
        assert first_motion <= p["mission"]["maximum_takeoff_wait_s"]
        corridors = m["observed_navigation"]["mission"]["vertical_corridors"]
        assert corridors[0]["phase"] == "TAKEOFF" and corridors[0]["accepted"]
        assert corridors[0]["wall_s"] >= accepted[0]["wall_s"]
    result = {
        "status": "PASS",
        "source_manifest_sha256": hashlib.sha256(path.read_bytes()).hexdigest(),
        "proofs_reconstructed": checked,
        "accepted_proofs": accepted,
        "first_takeoff_s": first_motion,
        "measurement_and_pose_only": True,
        "full_vertical_capsule_still_required": True,
    }
    with path.with_name("bootstrap-proof-audit.json").open("x") as f:
        json.dump(result, f, indent=2)
    return result
