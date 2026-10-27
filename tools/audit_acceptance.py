"""Independent full-rate state, continuous-clearance and provenance audits for G7."""

import csv
import hashlib
import json
from itertools import zip_longest
from pathlib import Path

import numpy as np

from core.params import load_params
from navigation.acceptance import ROOT, configuration
from navigation.world import Box, segment_box_distance
from tools.audit_mission import audit as mission_audit


def audit(
    path,
    case_id,
    *,
    certificate_development=False,
    catalog_version="v1",
    noise_case_id=None,
    bootstrap_development=False,
    takeoff_development=False,
    covariance_development=False,
    guarded_covariance=False,
    guarded_forest=False,
):
    path = Path(path)
    if catalog_version not in {"v1", "v2"} or (certificate_development and catalog_version != "v1"):
        raise ValueError("Invalid acceptance audit scope")
    prior = path.with_name(
        "guarded-forest-audit.json"
        if guarded_forest
        else "guarded-covariance-audit.json"
        if guarded_covariance
        else "covariance-matching-audit.json"
        if covariance_development
        else "takeoff-startup-audit.json"
        if takeoff_development
        else "bootstrap-noise-audit.json"
        if bootstrap_development
        else "sensor-noise-audit.json"
        if noise_case_id is not None
        else "certificate-development-audit.json"
        if certificate_development
        else "phase7-v2-audit.json"
        if catalog_version == "v2"
        else "phase7-audit.json"
    )
    identity = hashlib.sha256(path.read_bytes()).hexdigest()
    if prior.exists():
        result = json.loads(prior.read_text())
        assert result["source_manifest_sha256"] == identity
        return result
    if noise_case_id is not None:
        if certificate_development or catalog_version != "v1":
            raise ValueError("Noise development is a separate audit scope")
        from navigation.noise_development import configuration as noise_configuration

        if bootstrap_development:
            from navigation.bootstrap_development import configuration as noise_configuration
        if takeoff_development:
            from navigation.takeoff_development import configuration as noise_configuration
        if covariance_development:
            from navigation.covariance_development import configuration as noise_configuration
        if guarded_covariance:
            from navigation.guarded_covariance_development import configuration as noise_configuration
        if guarded_forest:
            from navigation.guarded_forest_development import configuration as noise_configuration

        _catalog, row, protocol, case = noise_configuration(noise_case_id)
    elif catalog_version == "v2":
        from navigation.acceptance_v2 import configuration as selected_configuration

        _catalog, row, protocol, case = selected_configuration(case_id)
    elif certificate_development:
        from navigation.certificate_development import configuration as development_configuration

        _catalog, row, protocol, case = development_configuration(case_id)
    else:
        _catalog, row, protocol, case = configuration(case_id)
    m = json.loads(path.read_text())
    assert m["status"] == "COMPLETED" and m["acceptance_eligible"] and m["completed_landing"]
    assert m["physical_state_authority"] == "FORMAL_PYTHON_PLANT"
    assert m["observation_source"] == row["feedback_source"]
    dt = m["dt_physics_s"]
    assert dt == 0.001
    assert m["sample_count"] * dt <= protocol["navigation"]["maximum_duration_s"]
    assert m["known_map_protocol"] == protocol
    assert (
        hashlib.sha256(path.with_name("samples.csv").read_bytes()).hexdigest()
        == m["samples_sha256"]
    )
    scene = json.loads(path.with_name("world.json").read_text())
    assert scene["obstacles"] == case["obstacles"]
    boxes = [Box.parse(b) for b in case["obstacles"]]
    params = load_params(ROOT / "configs/quad_params.yaml")
    initial = np.array(m["scenario"]["initial_position_m"], dtype=float)
    ground = m["protocol"]["ground"]
    initial[2] = (
        ground["height_m"]
        + ground["leg_height_m"]
        - params.body.mass_kg * params.environment.gravity_mps2 / ground["total_stiffness_Npm"]
    )
    previous = initial
    state_hash = hashlib.sha256()
    minimum = float("inf")
    maximum_bound = 0.0
    count = 0
    fields = ("px", "py", "pz", "vx", "vy", "vz", "qw", "qx", "qy", "qz", "wx", "wy", "wz")
    with (
        path.with_name("samples.csv").open(newline="") as states,
        path.with_name("clearance.csv").open(newline="") as clearances,
    ):
        for sample, clearance in zip_longest(csv.DictReader(states), csv.DictReader(clearances)):
            assert sample is not None and clearance is not None
            count += 1
            assert int(sample["state_index"]) == count and int(clearance["step_index"]) == count - 1
            assert abs(float(sample["sim_time_s"]) - count * dt) < 1e-10
            assert sample["observation_source"] == row["feedback_source"]
            vector = np.array([float(sample[k]) for k in fields])
            state_hash.update(vector.tobytes())
            end = vector[:3]
            bound = float(clearance["dense_curve_deviation_bound_m"])
            assert bound >= 0.0
            obstacle = min(segment_box_distance(previous, end, b) for b in boxes)
            low, high = protocol["world_min_enu_m"], protocol["world_max_enu_m"]
            boundary = min(
                *(min(previous[a], end[a]) - low[a] for a in (0, 1)),
                *(high[a] - max(previous[a], end[a]) for a in range(3)),
            )
            lower = min(obstacle, boundary) - protocol["body_envelope_radius_m"] - bound
            assert abs(lower - float(clearance["minimum_surface_clearance_lower_bound_m"])) < 1e-9
            assert lower >= protocol["minimum_surface_clearance_m"] - 1e-12
            minimum = min(minimum, lower)
            maximum_bound = max(maximum_bound, bound)
            previous = end
    assert count == m["sample_count"] == m["continuous_audit"]["interval_count"]
    assert state_hash.hexdigest() == m["state_sha256"]
    assert abs(minimum - m["continuous_audit"]["minimum_surface_clearance_lower_bound_m"]) < 1e-9
    assert (
        abs(maximum_bound - m["continuous_audit"]["maximum_dense_curve_chord_deviation_bound_m"])
        < 1e-12
    )
    assert (
        m["continuous_audit"]["collision_count"]
        == m["continuous_audit"]["clearance_violations"]
        == 0
    )
    for key, value in m["metrics"].items():
        if key in m["protocol"]["gates"]:
            assert value <= m["protocol"]["gates"][key] + 1e-10, (key, value)
    with path.with_name("controls.jsonl").open() as stream:
        for line in stream:
            c = json.loads(line)
            assert c["source"] == row["feedback_source"]
            assert -0.000000001 <= c["time_s"] - c["observation_timestamp_s"] <= 0.010000001
    if row["feedback_source"] == "ESTIMATED":
        assert set(m["accepted_controller_sources"]) == {"ESTIMATED"}
        for key, value in m["estimation_metrics"].items():
            assert value <= m["estimated_protocol"]["gates"][key] + 1e-10
        assert (
            m["covariance_minimum_eigenvalue"]
            >= m["estimated_protocol"]["estimator"]["minimum_covariance_eigenvalue"]
        )
    physical = m["mission_physical_final"]
    assert physical["maximum_rotor_speed_radps"] < 1.0 and physical["contact_pad_count"] >= 2
    assert physical["speed_mps"] <= 0.05 and m["disarmed_at_s"] is not None
    assert np.linalg.norm(np.array(m["final_state"][:2]) - case["goal_m"][:2]) <= 0.15
    inherited = None
    if row["map_mode"] == "OBSERVED":
        inherited = mission_audit(path)
        nav = m["observed_navigation"]
        length = nav["executed_reference_length_m"]
        planning_wall = max(
            nav["maximum_planning_wall_s"],
            *(c["wall_s"] for c in nav["mission"]["vertical_corridors"]),
        )
        assert nav["localization_source"] == row["feedback_source"]
        assert nav["truth_geometry_input"] == "ABSENT_FROM_NAVIGATOR_INTERFACE"
        assert nav["local_plans"] >= 2 and nav["map_revisions"] >= 2
        assert nav["sensor_audit_first_seen"]
    else:
        length = m["planning"]["length_m"]
        planning_wall = m["planning"]["elapsed_wall_s"]
    assert length <= 20.0 and planning_wall <= 2.0
    result = {
        "status": "PASS",
        "scope": "BOUNDED_DELAYED_POSITION_FUSION_NOT_G7"
        if "delayed_position_fusion" in protocol
        else "L2_POSITION_TRANSPORT_CHARACTERIZATION_NOT_G7"
        if "position_transport_experiment" in protocol
        else "GUARDED_FOREST_L2_SPEED_DEVELOPMENT_NOT_G7"
        if "forest_speed_experiment" in protocol
        else f"GUARDED_FOREST_L{protocol['guarded_forest']['level']}_DEVELOPMENT_NOT_G7"
        if guarded_forest
        else "COVARIANCE_MATCHING_CHARACTERIZATION_NOT_G7"
        if covariance_development
        else "TAKEOFF_STARTUP_DEVELOPMENT_NOT_G7"
        if takeoff_development
        else "POSE_BOUNDED_BOOTSTRAP_DEVELOPMENT_NOT_G7"
        if bootstrap_development
        else "WHITE_SENSOR_NOISE_DEVELOPMENT_NOT_G7"
        if noise_case_id is not None
        else "DEVELOPMENT_REGRESSION_NOT_G7"
        if certificate_development
        else "PHASE7_V2_HELD_OUT"
        if catalog_version == "v2"
        else "G7",
        "source_manifest_sha256": identity,
        "case_id": case_id,
        "group": row["group"],
        "full_rate_physical_states_verified": count,
        "state_digest_reconstructed": True,
        "independent_continuous_clearance_reconstruction": True,
        "minimum_surface_clearance_m": minimum,
        "maximum_curve_bound_m": maximum_bound,
        "physical_elapsed_s": count * dt,
        "navigation_reference_length_m": length,
        "maximum_planning_wall_s": planning_wall,
        "maximum_tracking_error_m": m["metrics"]["tracking_max_m"],
        "feedback_source": row["feedback_source"],
        "observed_map_audit": inherited,
        "contact_and_motor_stop_verified": True,
    }
    with prior.open("x") as f:
        json.dump(result, f, indent=2)
    return result
