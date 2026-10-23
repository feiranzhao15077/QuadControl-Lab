"""The new estimator must actually fly the frozen tree solids, without map leakage."""

import json
import hashlib

import numpy as np
import pytest

from navigation.forest import configuration as forest_configuration
from navigation.guarded_covariance_development import configuration as guard_configuration
from navigation.guarded_forest_development import configuration, make_mission, specification_path
from navigation.measurement_noise import WhiteMeasurementNoise
from tests.unit.test_aided_inertial_navigation import packet


@pytest.mark.parametrize("level", [1, 2])
def test_joint_world_is_the_original_tree_solids_not_the_single_post_map(level):
    case_id = f"forest_l{level}_medium"
    _, row, protocol, case = configuration(case_id)
    forest, original, expected = forest_configuration(level)
    mission = make_mission(protocol, case)
    scene = json.loads(mission.world_json)
    assert case == expected
    assert scene["obstacles"] == expected["obstacles"]
    assert len(mission.world.boxes) == len(forest["obstacles"])
    assert scene["forest"]["tree_count"] == len(forest["trees"])
    assert scene["forest"]["level"] == level
    assert row["group"] == f"forest_l{level}_guarded_estimated"
    assert protocol["guarded_forest"]["protocol_sha256"] == hashlib.sha256(
        specification_path(case_id).read_bytes()
    ).hexdigest()
    assert scene["forest"]["geometry_sha256"] == forest["geometry_sha256"]
    assert any("canopy" in b.id for b in mission.world.boxes)
    assert not mission.world.line_free(case["start_m"], case["goal_m"])
    assert protocol["flight_gate_overrides"] == original["flight_gate_overrides"]


@pytest.mark.parametrize("level", [1, 2])
def test_guarded_model_scan_and_startup_transfer_without_leaking_tree_map(level):
    _, _, protocol, case = configuration(f"forest_l{level}_medium")
    _, _, base, _ = guard_configuration("guard_observed_medium")
    mission = make_mission(protocol, case)
    for key in ("sensor", "navigation", "mission", "measurement_noise",
                "estimator_noise_matching", "guarded_covariance", "reference_limit_overrides"):
        assert protocol[key] == base[key]
    nav = mission.navigator
    assert not {"forest", "trees", "obstacles", "reachable", "forest_spec_sha256",
                "measurement_noise", "guarded_forest", "occlusion_probe",
                "preflight_bypass_points_enu_m"} & nav.protocol.keys()
    assert not hasattr(nav, "world") and not hasattr(nav, "depth_sensor")
    assert nav.source == "ESTIMATED"


@pytest.mark.parametrize("level", [1, 2])
def test_repeat_reuses_declared_noise_and_other_seeds_preserve_identical_geometry(level):
    prefix = f"forest_l{level}_medium"
    spec = json.loads(specification_path(prefix).read_text())
    cases, packets = [], {}
    for task in spec["tasks"]:
        _, _, protocol, case = configuration(task["id"])
        assert protocol["measurement_noise"]["seed"] == task["seed"]
        cases.append(case)
        noise = WhiteMeasurementNoise(protocol["measurement_noise"], 0.005)
        _, record = noise.apply(packet(0.0, [0.0, 0.0, 0.0], 0.0))
        packets[task["id"]] = record
    assert all(case == cases[0] for case in cases)
    assert packets[prefix] == packets[prefix + "_repeat"]
    assert not np.array_equal(packets[prefix]["position_error_m"],
                              packets[prefix + "_seed2"]["position_error_m"])
