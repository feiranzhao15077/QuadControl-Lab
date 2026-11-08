"""Independent pillar/wide-gate scene using generic estimated observed-map navigation."""

import copy
import json
from pathlib import Path

from navigation.curve_speed import SpeedCurveMission

ROOT = Path(__file__).resolve().parents[1]


def read(path):
    return json.loads(path.read_text(encoding='utf-8'))


def make_mission(spec):
    folder = ROOT/'configs/autonomy'
    tier = copy.deepcopy(read(folder/spec['base_tier']))
    tier.update(protocol_id=spec['protocol_id'], fixture_sensor_range_m=spec['sensor_range_m'])
    task = {'id': spec['protocol_id'], 'layout': 'fixture', 'inject_stale_depth': False}
    mission = SpeedCurveMission(
        tier, task, read(folder/'phase2_truth_navigation.json'),
        read(folder/'continuous_curve_v1.json'),
        read(folder/'curve_forward_v1.json') | read(folder/'curve_braking_sight_v1.json'),
        fixture_case=spec['case'])
    mission.protocol['pillar_gate_experiment'] = {
        'protocol_id': spec['protocol_id'], 'input': 'START_AND_FINAL_GOAL_ONLY',
        'opening_width_m': spec['opening']['width_m'],
        'opening_height_m': spec['opening']['height_m']}
    # Existing qualified ground-consumer adapter; raw plant state is unchanged.
    mission.protocol['ground_attitude_execution'] = 'EXPLICIT_UNIT_ATTITUDE_GROUND_VIEW_V1'
    return mission
