"""Independent snapshot reconstruction and future-join admission audit."""

import hashlib
import pickle
from copy import deepcopy

import numpy as np

from core.contracts.depth_measurement import DepthFrame
from core.state import QuadState
from navigation.async_curve_worker import restore_map
from navigation.observed_map import ObservedMap
from navigation.unknown import navigator_settings
from tools.accept_continuous_curve import pva
from tools.accept_curve_forward import audit_front
from tools.accept_curve_speed import (
    audit_stop,
    reference_stop_displacement_bound,
    samples,
    verify_runway_spans,
)
from tools.accept_rolling import read, rows, sha
from tools.accept_rolling_coverage import audit_physics
from tools.audit_curve_certificate import restrict_matrix


def equal_snapshot(space, saved):
    assert space.cells == saved.cells and space.revision == saved.revision
    assert [b.document() for b in space.boxes] == [b.document() for b in saved.boxes]
    for name in ("spheres", "certified_capsules"):
        a, b = getattr(space, name), getattr(saved, name)
        assert len(a) == len(b)
        for left, right in zip(a, b, strict=True):
            assert all(np.array_equal(x, y) for x, y in zip(left, right, strict=True))
    for name in ("views", "scan_views"):
        a, b = getattr(space, name), getattr(saved, name)
        assert list(a) == list(b)
        for key in a:
            assert a[key].source == b[key].source == "ESTIMATED"
            assert a[key].packet.document() == b[key].packet.document()
            assert np.array_equal(a[key].origin, b[key].origin)
            assert np.array_equal(a[key].rotation, b[key].rotation)


def audit(path, spec, role, sight):
    manifest = read(path)
    protocol = manifest["known_map_protocol"]
    if role != "stale":
        audit_physics(path)
    else:
        assert manifest["status"] == "FAILED"
        failure = manifest["observed_navigation"]["mission"]["fault"]
        assert failure["hover_verified_at_s"] > failure["time_s"]
    events = list(rows(path.with_name("events.jsonl")))
    packets = {p["sequence"]: p for p in rows(path.with_name("depth.jsonl"))}
    indices = {
        round(e["time_s"] / 0.001)
        for e in events
        if e["kind"] in {"depth_map_update", "async_request", "curve_plan_committed"}
    }
    estimates = {
        r["sample_index"]: r
        for r in rows(path.with_name("estimation.jsonl"))
        if r["sample_index"] in indices
    }
    space = ObservedMap(navigator_settings(protocol))
    requests, armed = {}, {}
    prior = takeoff_end = None
    joins = []
    stop = moving = None
    limits = {"speed_mps": 1.0, "acceleration_mps2": 0.485, "jerk_mps3": 0.99}
    for event in events:
        kind = event["kind"]
        if kind == "depth_map_update":
            packet = DepthFrame(**packets[event["frame_sequence"]])
            pose = estimates[packet.sample_index]
            assert pose["source"] == event["localization_source"] == "ESTIMATED"
            state = QuadState.from_vector(np.array(pose["estimate_state"]))
            assert np.array_equal(state.position_world_m, event["position_used_enu_m"])
            assert np.array_equal(state.attitude_wb, event["attitude_used_wxyz"])
            space.update(packet, state, "ESTIMATED")
        elif kind == "bootstrap_certificate":
            assert space.bootstrap(protocol["navigation"]) == event["accepted"]
        elif kind == "mission_corridor" and event["accepted"]:
            start, end = np.array(event["start_enu_m"]), np.array(event["end_enu_m"])
            assert space.certify(start, end, 7)[0]
            if event["phase"] == "TAKEOFF":
                takeoff_end = end
        elif kind == "mission_transition" and event["reason"] == "TAKEOFF_REFERENCE_COMPLETE":
            space.spheres.append((takeoff_end, space.radius))
        elif kind == "certified_local_plan":
            start, end = np.array(event["start_enu_m"]), np.array(event["target_enu_m"])
            assert space.certify(start, end, 7)[0]
            space.spheres.append((end, space.radius))
        elif kind == "async_request":
            file = path.parent / "async-proposals" / event["request_file"]
            assert sha(file) == event["request_sha256"]
            request = pickle.loads(file.read_bytes())
            assert hashlib.sha256(request["map_bytes"]).hexdigest() == event["snapshot_sha256"]
            equal_snapshot(space, restore_map(request["map_bytes"]))
            pose = estimates[event["request_step"]]
            assert (
                np.max(np.abs(np.array(request["estimated_state"]) - pose["estimate_state"]))
                < 1e-12
            )
            assert prior["certificate_sha256"] == request["prior_sha256"]
            assert request["previous"]["start_s"] == prior["start_s"]
            assert request["previous"]["duration_s"] == prior["duration_s"]
            assert np.array_equal(request["previous"]["controls"], prior["controls_enu_m"])
            assert request["join_s"] - event["time_s"] > 0
            requests[event["request_id"]] = (event, request, deepcopy(space), deepcopy(prior))
        elif kind == "async_candidate_armed":
            assert event["physics_steps_advanced"] >= 10
            assert event["control_boundaries_advanced"] >= 1
            assert event["planning_service_wall_s"] < 0.1
            assert event["time_s"] < event["future_start_s"]
            armed[event["request_id"]] = event
        elif kind == "async_rejected":
            assert event["request_id"] in requests
            assert event["retained_certificate_sha256"] == prior["certificate_sha256"]
            if role == "reject":
                assert event["reason"] == "INJECTED_ADMISSION_DENIAL"
            elif role == "late":
                assert event["reason"] in {"RESULT_DEADLINE", "WORKER_DEADLINE"}
        elif kind == "curve_plan_committed":
            proof = event["proof"]
            if event.get("async"):
                request_event, request, snapshot, old = requests[event["request_id"]]
                assert event["request_id"] in armed
                assert proof["start_s"] == event["time_s"] == request["join_s"]
                assert (
                    event["prior_certificate_sha256"]
                    == prior["certificate_sha256"]
                    == old["certificate_sha256"]
                )
                assert (
                    event["planning_wall_s"] < 0.1
                    and event["physics_steps_advanced"] == spec["settings"]["lead_physics_steps"]
                )
                assert not event["derived_chord_certificate"]
                verify_runway_spans(
                    snapshot,
                    proof,
                    limits,
                    protocol["runway_turn"]["turn_split_depth"],
                    require_axis=False,
                )
                assert proof["stop_duration_s"] == protocol["mission"]["stop_duration_s"]
                assert (
                    reference_stop_displacement_bound(proof) + 2 * protocol["tracking_budget_m"]
                    <= protocol["mission"]["stop_distance_m"]
                )
                for a, b in zip(
                    pva(old, event["time_s"]), pva(proof, event["time_s"]), strict=True
                ):
                    assert np.max(np.abs(a - b)) < 1e-10
                controls = np.array(old["controls_enu_m"])
                u = (event["time_s"] - old["start_s"]) / old["duration_s"]
                prefix = restrict_matrix(5, 0.0, u) @ controls

                def length(points):
                    return float(np.linalg.norm(np.diff(points, axis=0), axis=1).sum())

                assert abs(length(prefix) - event["executed_prefix_charge_m"]) < 1e-8
                assert (
                    abs(
                        length(np.array(proof["controls_enu_m"]))
                        - event["charged_control_polygon_m"]
                    )
                    < 1e-8
                )
                assert (
                    event["cumulative_reference_budget_m"]
                    <= protocol["navigation"]["maximum_executed_path_m"]
                )
                # Independently test every new measured hit, not just the parent's cached list.
                for other in events:
                    if (
                        other["kind"] != "depth_map_update"
                        or not request_event["time_s"] < other["time_s"] <= event["time_s"]
                    ):
                        continue
                    packet = DepthFrame(**packets[other["frame_sequence"]])
                    rotation = QuadState.from_vector(
                        np.array(estimates[packet.sample_index]["estimate_state"])
                    ).rotation_wb
                    from core.contracts.depth_measurement import view_rotation

                    rotation = rotation @ view_rotation(packet.view_index, packet.scan_roll_rad)
                    hits = (
                        np.array(other["position_used_enu_m"])
                        + (space.rays[packet.hit_mask] * packet.ranges_m[packet.hit_mask, None])
                        @ rotation.T
                    )
                    for part in proof["span_certificates"]:
                        gap = np.maximum(
                            np.maximum(
                                np.array(part["center_low_enu_m"]) - hits,
                                hits - np.array(part["center_high_enu_m"]),
                            ),
                            0.0,
                        )
                        assert not np.any(
                            np.linalg.norm(gap, axis=1) < space.radius - space.margin - 1e-6
                        )
                joins.append(event)
            else:
                verify_runway_spans(space, proof, limits, protocol["runway_turn"]["split_depth"])
                space.certified_capsules.append(tuple(np.array(proof["controls_enu_m"])[[0, -1]]))
            space.spheres.append((np.array(proof["controls_enu_m"][-1]), space.radius))
            prior = proof
        elif kind == "mission_fault":
            assert role == "stale"
            stop = audit_stop(
                path,
                manifest,
                event,
                prior,
                samples(path),
                protocol["mission"],
                spec["gates"]["minimum_chain_speed_mps"],
            )
    if role in {"nominal", "stale"}:
        assert len(joins) >= spec["gates"]["minimum_active_splices"], len(joins)
        states = samples(path)
        window = states[
            (states[:, 0] >= joins[0]["time_s"])
            & (states[:, 0] <= joins[-1]["time_s"] + joins[-1]["proof"]["duration_s"])
        ]
        speed = np.linalg.norm(window[:, 1:4], axis=1)
        slow = np.flatnonzero(speed < spec["gates"]["minimum_chain_speed_mps"])
        if len(slow):
            window, speed = window[: slow[0]], speed[: slow[0]]
        assert len(window) and window[-1, 0] >= joins[-1]["time_s"] + 0.3
        assert speed.min() >= spec["gates"]["minimum_chain_speed_mps"]
        vectors = window[:, 1:3]
        horizontal = np.linalg.norm(vectors, axis=1)
        angle = np.degrees(
            np.arccos(np.clip(vectors @ vectors[0] / (horizontal * horizontal[0]), -1.0, 1.0))
        )
        assert angle.max() >= spec["gates"]["minimum_heading_change_deg"]
        moving = {
            "start_s": float(window[0, 0]),
            "end_s": float(window[-1, 0]),
            "minimum_physical_speed_mps": float(speed.min()),
            "maximum_heading_change_deg": float(angle.max()),
        }
        if role == "stale":
            assert stop is not None
    else:
        assert not joins
        if role != "disabled":
            assert any(e["kind"] == "async_rejected" for e in events)
    front = audit_front(path, manifest, sight, "sight_nominal")
    return {
        "status": "PASS",
        "manifest": str(path),
        "physical_status": manifest["status"],
        "sim_s": manifest["sample_count"] * 0.001,
        "wall_s": manifest["elapsed_wall_s"],
        "rtf": manifest["sample_count"] * 0.001 / manifest["elapsed_wall_s"],
        "active_splices": len(joins),
        "moving_chain": moving,
        "certified_stop": stop,
        "metrics": manifest["metrics"],
        "join_service_wall_s": [e["planning_wall_s"] for e in joins],
        "request_to_activation_wall_s": [e["request_to_activation_wall_s"] for e in joins],
        "front": front,
    }
