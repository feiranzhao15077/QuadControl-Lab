"""Audit capture-to-use and heading coverage on immutable formal-flight records."""

from bisect import bisect_right
from itertools import pairwise

import numpy as np

from core.contracts.depth_measurement import view_rotation
from core.state import rotation_from_quaternion
from tools.accept_rolling import read, rows


def distribution(values):
    data = np.asarray(values, dtype=float)
    assert data.size > 0
    p50, p95, p99 = np.quantile(data, [.5, .95, .99])
    return {"count": int(data.size), "min": float(data.min()), "p50": float(p50),
            "p95": float(p95), "p99": float(p99), "max": float(data.max())}


def assess_delivery(packets, control, sensor, delay):
    timestamps = [packet[0] for packet in packets]
    tx, ty = np.tan(np.deg2rad([sensor["horizontal_fov_deg"], sensor["vertical_fov_deg"]]) / 2)
    ages = []
    within_fov = timely = timely_forward = missing = 0
    for t, velocity in control:
        index = bisect_right(timestamps, t - delay + 1e-10) - 1
        if index < 0:
            missing += 1
            continue
        captured, basis = packets[index]
        age = t - captured
        ages.append(age)
        x, y, z = velocity @ basis
        forward = x > 0 and abs(y) <= tx*x and abs(z) <= ty*x
        fresh = age <= sensor["maximum_age_s"] + 1e-10
        within_fov += int(forward)
        timely += int(fresh)
        timely_forward += int(fresh and forward)
    count = len(control)
    return {"control_samples": count, "missing": missing, "capture_age_sim_s": distribution(ages),
            "fraction_fresh": timely / count, "fraction_direction_in_last_camera_fov": within_fov / count,
            "fraction_fresh_and_direction_in_fov": timely_forward / count}


def audit_depth_timing(path, settings):
    m = read(path)
    protocol = m["known_map_protocol"]
    sensor = protocol["sensor"]
    events = list(rows(path.with_name("events.jsonl")))
    frames = {r["sequence"]: r for r in rows(path.with_name("depth.jsonl"))}
    audits = {r["frame_sequence"]: r for r in rows(path.with_name("depth-audit.jsonl"))}
    motion = m["observed_navigation"]["mission"]
    start = motion["first_navigation_at_s"]
    finish = max(e["time_s"] for e in motion["transitions"] if e["from"] == "NAVIGATE")
    period = m["protocol"]["dt_inner_s"]
    stride = round(period / m["dt_physics_s"])
    speed_floor = settings["moving_control_speed_mps"]
    moving = []
    for r in rows(path.with_name("estimation.jsonl")):
        if start <= r["time_s"] <= finish and r["sample_index"] % stride == 0:
            assert r["source"] == "ESTIMATED"
            v = np.array(r["estimate_state"][3:6])
            if np.linalg.norm(v) >= speed_floor:
                moving.append((r["time_s"], v))
    all_views, front, measured_ages = [], [], []
    front_pixels = front_object_hits = 0
    front_free_radius = []
    latest, attempt_times, attempt_wall = None, [], []
    for event in events:
        kind = event["kind"]
        if kind == "depth_map_update":
            packet = frames[event["frame_sequence"]]
            t = packet["timestamp_s"]
            assert event["localization_source"] == "ESTIMATED"
            assert packet["sample_index"] == round(t / m["dt_physics_s"])
            measured_ages.append(event["time_s"] - t)
            assert measured_ages[-1] >= -1e-10
            basis = rotation_from_quaternion(np.array(event["attitude_used_wxyz"])) @ view_rotation(
                packet["view_index"], packet.get("scan_roll_rad", 0.))
            latest = t
            all_views.append((t, basis))
            if packet["view_index"] == 0:
                front.append((t, basis))
                if start <= t <= finish:
                    first_hits = audits[packet["sequence"]]["first_hit_ids"]
                    front_pixels += len(first_hits)
                    front_object_hits += sum(identity not in {"NONE", "WORLD_BOUNDARY"}
                                             for identity in first_hits)
                    front_free_radius.extend(packet["free_radius_m"])
        elif kind == "rolling_attempt":
            attempt_times.append(event["time_s"])
            attempt_wall.append(event["wall_s"])
        elif kind == "active_curve_decision" or (
            kind == "curve_plan_committed" and "prior_certificate_sha256" in event
        ):
            assert latest == event["latest_depth_time_s"]
    assert len(all_views) == len(frames) and max(measured_ages) <= sensor["maximum_age_s"]
    frame_times = [t for t, _ in all_views]
    front_times = [t for t, _ in front]
    delays = [{"selection": name, "injected_transport_delay_sim_s": delay,
               **assess_delivery(packets, moving, sensor, delay)}
              for name, packets in (("scan", all_views), ("body_front_only", front))
              for delay in settings["offline_delay_cases_s"]]
    proposal_budget = settings["proposed_planning_budget_wall_s"]
    reference_speed = m["protocol"]["reference_limits"]["speed_mps"]
    stop_s = protocol["mission"]["stop_duration_s"]
    beam = {"horizontal_fov_deg": sensor["horizontal_fov_deg"],
            "vertical_fov_deg": sensor["vertical_fov_deg"], "range_m": sensor["range_m"],
            "pixels": [sensor["width"], sensor["height"]],
            "scan_roll_pattern_deg": sensor["scan_roll_pattern_deg"],
            "range_noise": "IDEAL_DEPTH_NO_ADDED_RANGE_NOISE",
            "position_noise": "FROZEN_GUARDED_NOISY_ESTIMATED_LOCALIZATION"}
    return {
        "scope": "RECORDED_SIM_TIMING_AND_OFFLINE_DELIVERY_SCREEN_ONLY",
        "camera": beam, "moving_window_sim_s": [start, finish],
        "capture_period_sim_s": distribution([b-a for a, b in pairwise(frame_times)]),
        "front_revisit_sim_s": distribution([b-a for a, b in pairwise(front_times)]),
        "same_view_and_roll_revisit_sim_s": 6*len(sensor["scan_roll_pattern_deg"])*sensor["period_s"],
        "capture_to_map_sim_s": distribution(measured_ages),
        "control_period_sim_s": period, "active_maximum_capture_age_sim_s": sensor["maximum_age_s"],
        "front_pixels_measured": front_pixels,
        "front_obstacle_first_hit_fraction": front_object_hits / front_pixels,
        "front_conservative_free_radius_m": distribution(front_free_radius),
        "offline_delivery": delays,
        "planning": {"rolling_attempt_interval_sim_s": distribution([b-a for a, b in pairwise(attempt_times)]),
                     "rolling_attempt_wall_s": distribution(attempt_wall),
                     "active_legacy_timeout_wall_s": protocol["planner"]["timeout_s"],
                     "proposed_deadline_wall_s": proposal_budget,
                     "rolling_attempts_over_proposed_deadline": sum(t > proposal_budget for t in attempt_wall)},
        "current_reference_distance_budget": {
            "scope": "DESIGN_SCREEN_AT_0.15_MPS_ONLY_ASSUMING_RTF_1",
            "response_s": sensor["maximum_age_s"] + period + proposal_budget,
            "response_travel_m": reference_speed*(sensor["maximum_age_s"] + period + proposal_budget),
            "brake_distance_upper_bound_m": reference_speed*stop_s,
            "required_visible_centerline_m_before_vehicle_and_tracking_allowances":
                reference_speed*(sensor["maximum_age_s"] + period + proposal_budget + stop_s),
        },
    }
