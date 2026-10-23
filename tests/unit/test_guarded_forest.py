"""The new estimator must actually fly the frozen tree solids, without map leakage."""

import json

import numpy as np

from navigation.forest import configuration as forest_configuration
from navigation.guarded_covariance_development import configuration as guard_configuration
from navigation.guarded_forest_development import SPEC, configuration, make_mission
from navigation.measurement_noise import WhiteMeasurementNoise
from tests.unit.test_aided_inertial_navigation import packet


def test_joint_world_is_the_original_tree_solids_not_the_single_post_map():
    _, _, protocol, case = configuration("forest_l1_medium")
    forest, original, expected = forest_configuration(1)
    mission = make_mission(protocol, case)
    scene = json.loads(mission.world_json)
    assert case == expected
    assert scene["obstacles"] == expected["obstacles"]
    assert len(mission.world.boxes) == 28 and scene["forest"]["tree_count"] == 7
    assert scene["forest"]["geometry_sha256"] == forest["geometry_sha256"]
    assert any("canopy" in b.id for b in mission.world.boxes)
    assert not mission.world.line_free(case["start_m"], case["goal_m"])
    assert protocol["flight_gate_overrides"] == original["flight_gate_overrides"]


def test_guarded_model_scan_and_startup_transfer_without_leaking_tree_map():
    _, _, protocol, case = configuration("forest_l1_medium")
    _, _, base, _ = guard_configuration("guard_observed_medium")
    mission = make_mission(protocol, case)
    for key in ("sensor", "navigation", "mission", "measurement_noise",
                "estimator_noise_matching", "guarded_covariance", "reference_limit_overrides"):
        assert protocol[key] == base[key]
    nav = mission.navigator
    assert not {"forest", "trees", "obstacles", "reachable", "forest_spec_sha256",
                "measurement_noise", "guarded_forest"} & nav.protocol.keys()
    assert not hasattr(nav, "world") and not hasattr(nav, "depth_sensor")
    assert nav.source == "ESTIMATED"


def test_repeat_reuses_declared_noise_and_other_seeds_preserve_identical_geometry():
    spec = json.loads(SPEC.read_text())
    cases, packets = [], {}
    for task in spec["tasks"]:
        _, _, protocol, case = configuration(task["id"])
        assert protocol["measurement_noise"]["seed"] == task["seed"]
        cases.append(case)
        noise = WhiteMeasurementNoise(protocol["measurement_noise"], 0.005)
        _, record = noise.apply(packet(0.0, [0.0, 0.0, 0.0], 0.0))
        packets[task["id"]] = record
    assert all(case == cases[0] for case in cases)
    assert packets["forest_l1_medium"] == packets["forest_l1_medium_repeat"]
    assert not np.array_equal(packets["forest_l1_medium"]["position_error_m"],
                              packets["forest_l1_medium_seed2"]["position_error_m"])
