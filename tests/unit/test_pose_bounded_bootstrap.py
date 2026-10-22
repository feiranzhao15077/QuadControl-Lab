"""Geometric admission/rejection, legacy isolation, and fixed protocol limits."""

import copy
import json
from types import SimpleNamespace

import numpy as np
import pytest

from core.contracts.depth_measurement import DepthFrame
from core.state import quaternion_from_euler_zyx, rotation_from_quaternion
from navigation.bootstrap_development import SPEC, configuration
from navigation.noise_development import configuration as original_configuration
from navigation.observed_map import ObservedMap


def protocol():
    return configuration("boot_observed_medium")[2]


def scanned(p=None, translation=0.00315, angle=0.0, limit=4.0, count=24):
    p = protocol() if p is None else p
    mapping = ObservedMap(p)
    pattern = p["sensor"]["scan_roll_pattern_deg"]
    for i in range(count):
        values = np.full(96, 4.0)
        values[17] = limit
        packet = DepthFrame(
            i * 0.05,
            i * 50,
            i,
            i % 6,
            np.full(96, 4.0),
            values,
            np.zeros(96, bool),
            source=p["sensor"]["source"],
            scan_roll_rad=np.deg2rad(pattern[(i // 6) % len(pattern)]),
        )
        pose = SimpleNamespace(
            position_world_m=np.array([(-1) ** i * translation, 0.0, 0.118]),
            rotation_wb=rotation_from_quaternion(
                quaternion_from_euler_zyx((-1) ** i * angle, 0.0, 0.0)
            ),
        )
        mapping.update(packet, pose, "ESTIMATED")
    return mapping


def test_valid_jitter_replaces_proxy_gate_with_whole_sphere_proof():
    p = protocol()
    mapping = scanned(p)
    assert mapping.bootstrap(p["navigation"])
    proof = mapping.bootstrap_proof
    assert proof["origin_spread_m"] == pytest.approx(0.0063)
    assert proof["required_angle_deg"] < proof["angular_limit_deg"] <= 12.0 + 1e-12
    assert proof["inner_prior_radius_m"] == pytest.approx(0.3)
    assert len(proof["zero_roll_sequences"]) == 6 and len(proof["frame_sequences"]) == 24
    assert mapping.certify([0, 0, 0.118], [0, 0, 2.5], 7)[0]
    old = copy.deepcopy(p)
    old["navigation"].pop("bootstrap_model")
    legacy = scanned(old)
    assert not legacy.bootstrap(old["navigation"]) and not legacy.spheres


def test_angular_jitter_must_fit_actual_fov_inset_with_pose_budget():
    p = protocol()
    mapping = scanned(p, translation=0.0, angle=np.deg2rad(0.2))
    assert mapping.bootstrap(p["navigation"])
    assert mapping.bootstrap_proof["attitude_spread_deg"] == pytest.approx(0.4)
    unsafe = scanned(p, translation=0.0, angle=np.deg2rad(2.0))
    assert not unsafe.bootstrap(p["navigation"]) and not unsafe.spheres


@pytest.mark.parametrize("kwargs", [{"count": 23}, {"translation": 0.02}, {"limit": 0.5}])
def test_missing_scan_large_uncertainty_and_subpixel_short_bound_fail_closed(kwargs):
    p = protocol()
    mapping = scanned(p, **kwargs)
    assert not mapping.bootstrap(p["navigation"])
    assert not mapping.spheres and not mapping.certified_capsules


def test_camera_cone_margin_comes_from_side_plane_distance():
    p = protocol()
    mapping = scanned(p, translation=0.0)
    assert mapping.bootstrap(p["navigation"])
    direction = np.ones(3) / np.sqrt(3)
    normal = np.array([np.sqrt(3), -1.0, 0.0]) / 2
    expected = np.rad2deg(np.arcsin(direction @ normal))
    assert mapping.bootstrap_proof["angular_inset_deg"] == pytest.approx(expected)
    p["sensor"]["horizontal_fov_deg"] = 90.0
    narrow = scanned(p, translation=0.0)
    assert not narrow.bootstrap(p["navigation"])


def test_no_zero_roll_evidence_cannot_use_zero_roll_coverage_lemma():
    p = protocol()
    p["sensor"]["scan_roll_pattern_deg"] = [10.0, 20.0, 30.0, 40.0]
    mapping = scanned(p, translation=0.0)
    assert not mapping.bootstrap(p["navigation"]) and not mapping.spheres


@pytest.mark.parametrize("budget", [-0.01, float("nan")])
def test_invalid_pose_budget_rejected(budget):
    p = protocol()
    p["sensor"]["position_budget_m"] = budget
    with pytest.raises(ValueError, match="pose budgets"):
        ObservedMap(p)


def test_remaining_angular_budget_cannot_be_used_when_prior_ball_disappears():
    p = protocol()
    p["sensor"]["position_budget_m"] = 0.3
    mapping = scanned(p, translation=0.0)
    assert not mapping.bootstrap(p["navigation"]) and not mapping.spheres


def test_initial_prior_is_never_reset_at_a_later_camera_origin():
    p = protocol()
    mapping = scanned(p, translation=0.0)
    original = mapping.initial_prior_center.copy()
    for v in mapping.scan_views.values():
        v.origin += np.array([0.15, 0.0, 0.0])
    assert np.array_equal(mapping.initial_prior_center, original)
    assert not mapping.bootstrap(p["navigation"]) and not mapping.spheres
    assert mapping.bootstrap_proof["inner_prior_radius_m"] == pytest.approx(0.15)


def test_development_changes_only_bootstrap_policy_and_predeclared_extra_seeds():
    spec = json.loads(SPEC.read_text())
    assert len(spec["tasks"]) == 9
    assert len({t["id"] for t in spec["tasks"]}) == 9
    for t in spec["tasks"]:
        _, row, p, case = configuration(t["id"])
        _, prior_row, prior, prior_case = original_configuration(t["base_task_id"])
        assert row == prior_row and case == prior_case
        navigation = copy.deepcopy(p["navigation"])
        navigation.pop("bootstrap_model")
        assert navigation == prior["navigation"]
        for key in ("sensor", "mission", "flight_gate_overrides", "reference_limit_overrides"):
            assert p[key] == prior[key]
        assert p["measurement_noise"] == {**prior["measurement_noise"], "seed": t["seed"]}
