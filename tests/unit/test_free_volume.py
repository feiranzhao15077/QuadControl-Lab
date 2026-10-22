"""Geometric safety boundaries and static certificate lifetime, independent of flights."""

import copy
from types import SimpleNamespace

import numpy as np
import pytest

from core.contracts.depth_measurement import DepthFrame, calibration
from navigation.free_volume import balls_in_view, cone_support
from navigation.observed_map import ObservedMap
from navigation.unknown import configuration, navigator_settings


def settings():
    protocol = navigator_settings(configuration())
    protocol["navigation"]["certificate_model"] = "EUCLIDEAN_BEAM_UNION_V2"
    return protocol


def test_cone_support_interior_edge_and_back_facing_corner():
    ul, uh, vl, vh = (np.array([v]) for v in (-0.2, 0.2, -0.1, 0.1))
    points = np.array([[2.0, 0.0, 0.0], [0.0, 1.0, 0.0], [-1.0, 0.0, 0.0]])
    expected = [2.0, 0.2 / np.sqrt(1.04), -1 / np.sqrt(1.05)]
    np.testing.assert_allclose(cone_support(points, ul, uh, vl, vh)[:, 0], expected, atol=2e-12)


def test_ball_rejects_radial_boundary_fov_boundary_and_one_unsafe_pixel():
    p = settings()
    ul, uh, vl, vh, _ = calibration(p["sensor"])
    bounds = np.full(len(ul), 2.0)
    centers = np.array([[1.0, 0.0, 0.0], [1.95, 0.0, 0.0], [1.0, 0.0, 0.0]])
    result = balls_in_view(centers, np.array([0.1, 0.1, 0.9]), bounds, ul, uh, vl, vh)
    assert result.tolist() == [True, False, False]
    bounds[(ul <= 0) & (uh >= 0) & (vl <= 0) & (vh >= 0)] = 0.5
    assert not balls_in_view(centers[:1], np.array([0.1]), bounds, ul, uh, vl, vh)[0]


def test_accepted_balls_do_not_include_sampled_unsafe_cone_tails():
    # Deliberately unrelated random cones, directions and radial lower bounds.
    rng = np.random.default_rng(20261021)
    p = settings()
    ul, uh, vl, vh, _ = calibration(p["sensor"])
    bounds = rng.uniform(0.5, 4.0, len(ul))
    centers = rng.uniform([0.2, -0.8, -0.8], [3.5, 0.8, 0.8], (100, 3))
    radii = rng.uniform(0.01, 0.15, 100)
    accepted = balls_in_view(centers, radii, bounds, ul, uh, vl, vh)
    assert accepted.any() and (~accepted).any()
    for center, radius in zip(centers[accepted], radii[accepted], strict=True):
        u = rng.uniform(ul[:, None], uh[:, None], (len(ul), 20))
        v = rng.uniform(vl[:, None], vh[:, None], (len(ul), 20))
        directions = np.stack([np.ones_like(u), u, v], axis=-1)
        directions /= np.linalg.norm(directions, axis=-1, keepdims=True)
        radial = np.maximum(bounds[:, None], directions @ center)
        unsafe = directions * radial[:, :, None]
        assert np.min(np.linalg.norm(unsafe - center, axis=-1)) > radius


def test_only_proven_capsules_survive_sensor_view_replacement():
    protocol = settings()
    mapping = ObservedMap(protocol)
    mapping.spheres.append((np.zeros(3), 4.0))
    assert mapping.certify([0, 0, 0], [1, 0, 0], 7)[0]
    mapping.spheres.clear()
    assert mapping.certify([1, 0, 0], [0, 0, 0], 7) == (True, 0)
    assert not mapping.certify([0, 0, 0], [1, 0.01, 0], 0)[0]
    assert not mapping.certify([1, 0, 0], [2, 0, 0], 0)[0]
    assert len(mapping.certified_capsules) == 1
    fresh = ObservedMap(copy.deepcopy(protocol))
    assert not fresh.certify([1, 0, 0], [0, 0, 0], 0)[0]


def test_v2_cannot_certify_a_capsule_touching_a_measured_obstacle():
    protocol = settings()
    mapping = ObservedMap(protocol)
    _, _, _, _, rays = calibration(protocol["sensor"])
    # A fully observed wall at x=1; other five views are absent, never inferred.
    ranges = 1 / rays[:, 0]
    packet = DepthFrame(0.0, 0, 0, 0, ranges, np.full(len(rays), 1.0), np.ones(len(rays), bool))
    pose = SimpleNamespace(position_world_m=np.zeros(3), rotation_wb=np.eye(3))
    mapping.update(packet, pose, "ESTIMATED")
    assert not mapping.certify([0, 0, 0], [1, 0, 0], 7)[0]


def test_static_hit_contradiction_invalidates_reuse_by_terminating():
    mapping = ObservedMap(settings())
    mapping.spheres.append((np.zeros(3), 4.0))
    assert mapping.certify([0, 0, 0], [1, 0, 0], 7)[0]
    _, _, _, _, rays = calibration(mapping.settings)
    ranges = np.full(len(rays), 0.5)
    packet = DepthFrame(0.0, 0, 0, 0, ranges, ranges, np.ones(len(rays), bool))
    pose = SimpleNamespace(position_world_m=np.zeros(3), rotation_wb=np.eye(3))
    with pytest.raises(ValueError, match="STATIC_CERTIFICATE_CONTRADICTION"):
        mapping.update(packet, pose, "ESTIMATED")


def test_roll_calibration_is_orthonormal_and_legacy_packet_is_unchanged():
    from dataclasses import replace

    from core.contracts.depth_measurement import view_rotation

    a = DepthFrame(0.0, 0, 0, 0, np.ones(96), np.ones(96), np.zeros(96, bool))
    assert "scan_roll_rad" not in a.document()
    b = replace(a, scan_roll_rad=np.pi / 8)
    assert b.document()["scan_roll_rad"] == np.pi / 8
    for index in range(6):
        rotation = view_rotation(index, b.scan_roll_rad)
        np.testing.assert_allclose(rotation.T @ rotation, np.eye(3), atol=1e-15)
        np.testing.assert_array_equal(rotation[:, 0], view_rotation(index)[:, 0])
    with pytest.raises(ValueError, match="scan orientation"):
        replace(a, scan_roll_rad=float("nan"))


def test_uncommanded_scan_orientation_is_rejected_before_mapping():
    from navigation.online import NavigationRejected, ObservedNavigator

    protocol = settings()
    nav = ObservedNavigator(
        protocol,
        [0, 0, 2.5],
        [3, 0, 2.5],
        "ESTIMATED",
        {"speed_mps": 0.15, "acceleration_mps2": 0.15, "jerk_mps3": 0.3},
    )
    packet = DepthFrame(
        0.0,
        0,
        0,
        0,
        np.ones(96),
        np.ones(96),
        np.zeros(96, bool),
        source=protocol["sensor"]["source"],
        scan_roll_rad=np.pi / 8,
    )
    nav.receive(packet)
    with pytest.raises(NavigationRejected, match="DEPTH_TIMESTAMP_REJECTED"):
        nav.ingest(SimpleNamespace(step_index=0, time_s=0.0), None, "ESTIMATED")
    assert not nav.map.cells and not nav.map.views


def test_bootstrap_requires_full_scan_and_bounded_pose_spread():
    protocol = settings()
    pattern = [0.0, 22.5, 45.0, 67.5]
    protocol["sensor"]["scan_roll_pattern_deg"] = pattern
    mapping = ObservedMap(protocol)
    pose = SimpleNamespace(position_world_m=np.array([0.0, 0.0, 0.118]), rotation_wb=np.eye(3))
    for sequence in range(24):
        packet = DepthFrame(
            sequence * 0.05,
            sequence * 50,
            sequence,
            sequence % 6,
            np.full(96, 4.0),
            np.full(96, 4.0),
            np.zeros(96, bool),
            scan_roll_rad=np.deg2rad(pattern[sequence // 6]),
        )
        mapping.update(packet, pose, "ESTIMATED")
        if sequence == 5:
            assert not mapping.bootstrap(protocol["navigation"])
    assert mapping.bootstrap(protocol["navigation"])
    assert mapping.certify([0, 0, 0.118], [0, 0, 2.5], 7)[0]
    mapping.views[0].origin[0] += 0.01
    assert not mapping.bootstrap(protocol["navigation"])
