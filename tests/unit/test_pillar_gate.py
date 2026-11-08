"""Scene feasibility and the truth/observed navigation boundary."""

import copy

import numpy as np
import pytest

from navigation.curve_speed import SpeedCurveMission
from navigation.pillar_gate import ROOT, make_mission, read
from tools.accept_pillar_gate import geometry_screen


def test_fixture_requires_bypass_and_has_a_clear_wide_opening():
    spec = read(ROOT/'configs/autonomy/pillar_gate_v1.json')
    mission = make_mission(spec)
    report = geometry_screen(spec, mission.protocol)
    assert report['straight_route_blocked'] and report['audit_witness_feasible']
    assert abs(report['safety_radius_m']-1.2) < 1e-12
    nav = mission.navigator
    assert not nav.map.boxes and not nav.map.cells
    assert not hasattr(nav, 'world')
    assert 'reachable' not in nav.protocol and 'obstacles' not in nav.protocol
    assert 'audit_only_geometric_witness' not in nav.protocol
    np.testing.assert_array_equal(nav.plan.goal, [6., 0., 2.5])
    assert nav.plan.limits['speed_mps'] == .5 and nav.source == 'ESTIMATED'
    assert mission.front_camera.config['range_m'] == nav.protocol['sensor']['range_m'] == 6.


def test_two_meter_gap_fails_original_safety_envelope():
    spec = read(ROOT/'configs/autonomy/pillar_gate_v1.json')
    protocol = make_mission(spec).protocol
    narrow = copy.deepcopy(spec)
    narrow['opening']['width_m'] = 2.
    for box in narrow['case']['obstacles']:
        if box['id'] == 'wall-left':
            box['max_enu_m'][1] = -1.
        if box['id'] == 'wall-right':
            box['min_enu_m'][1] = 1.
    with pytest.raises(AssertionError):
        geometry_screen(narrow, protocol)


def test_legacy_layout_and_new_geometry_cannot_be_mixed():
    folder = ROOT/'configs/autonomy'
    tier = read(folder/'curve_speed_050_tracking_gains_v1.json')
    with pytest.raises(ValueError, match='explicit fixture layout'):
        SpeedCurveMission(tier, {'id':'bad','layout':'sparse'}, {}, {}, {}, fixture_case={})
