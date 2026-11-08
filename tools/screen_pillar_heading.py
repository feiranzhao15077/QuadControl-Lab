"""Causal heading screening on retained estimates; no new depth or flight claim."""

import argparse
import hashlib
import json
import math
import uuid
from pathlib import Path

import numpy as np

from core.contracts.depth_measurement import calibration
from core.state import rotation_from_quaternion
from tools.audit_curve_certificate import power_matrix

ROOT = Path(__file__).resolve().parents[1]
SPEC = ROOT/'configs/autonomy/pillar_heading_screen_v1.json'


def read(path):
    return json.loads(path.read_text(encoding='utf-8'))


def rows(path):
    return [json.loads(line) for line in path.read_text(encoding='utf-8').splitlines()]


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


class BoundedHeading:
    """Kinematic command candidate only; receives one current estimated velocity."""

    def __init__(self, settings):
        self.settings = settings
        self.angle = self.rate = 0.

    def step(self, velocity, dt):
        s = self.settings
        if math.hypot(*velocity) >= s['minimum_horizontal_speed_mps']:
            error = wrap(math.atan2(velocity[1], velocity[0])-self.angle)
            wanted = np.clip(s['angle_gain_per_s']*error, -s['rate_cap_radps'],
                             s['rate_cap_radps'])
        else:
            wanted = 0.
        delta = s['acceleration_cap_radps2']*dt
        self.rate += float(np.clip(wanted-self.rate, -delta, delta))
        self.angle += self.rate*dt
        return self.angle, self.rate


def fov_margin(local, radius, bounds):
    x, y, z = local
    ul, uh, vl, vh = bounds
    distances = [x]
    for coordinate, low, high in ((y, ul.min(), uh.max()), (z, vl.min(), vh.max())):
        distances.extend([(coordinate-low*x)/math.sqrt(1+low*low),
                          (high*x-coordinate)/math.sqrt(1+high*high)])
    return float(min(distances)-radius-1e-9)


def screen(path, spec):
    m = read(path)
    events = rows(path.with_name('events.jsonl'))
    estimates = rows(path.with_name('estimation.jsonl'))
    candidate = BoundedHeading(spec['candidate'])
    timeline, previous, max_rate, max_accel, last_rate = {}, None, 0., 0., 0.
    for state in estimates:
        assert state['source'] == 'ESTIMATED'
        t = state['time_s']
        dt = t-previous if previous is not None else 0.
        if dt > 0:
            _, rate = candidate.step(state['estimate_state'][3:5], dt)
            max_rate = max(max_rate, abs(rate))
            max_accel = max(max_accel, abs(rate-last_rate)/dt)
            last_rate = rate
        timeline[state['sample_index']] = candidate.angle
        previous = t
    settings = (m['known_map_protocol']['sensor']
                | m['known_map_protocol']['forward_experiment']['settings']['camera'])
    bounds = calibration(settings)[:4]
    frames = {r['packet']['sequence']: r for r in rows(path.with_name('front-depth.jsonl'))}
    gates = []
    for event in events:
        if event['kind'] != 'front_depth_gate':
            continue
        frame = frames[event['frame_sequence']]
        rotation = rotation_from_quaternion(np.array(frame['attitude_wxyz']))
        recorded_yaw = math.atan2(rotation[1, 0], rotation[0, 0])
        yaw = timeline[frame['packet']['sample_index']]
        delta = yaw-recorded_yaw
        c, s = math.cos(delta), math.sin(delta)
        hypothetical_rotation = np.array([[c,-s,0],[s,c,0],[0,0,1]]) @ rotation
        offset = np.array(event['probe_center_enu_m'])-frame['position_enu_m']
        radius = event['probe_radius_with_pose_margin_m']
        original = fov_margin(offset @ rotation, radius, bounds)
        hypothetical = fov_margin(offset @ hypothetical_rotation, radius, bounds)
        gates.append({'time_s': event['time_s'], 'actual_outcome': event['outcome'],
                      'candidate_command_yaw_deg': math.degrees(yaw),
                      'original_fov_margin_m': original,
                      'hypothetical_fov_margin_m': hypothetical,
                      'hypothetical_fov_only_covered': hypothetical > 0})
    turn_samples = []
    commits = [e for e in events if e['kind'] == 'curve_plan_committed']
    for i, event in enumerate(commits):
        proof = event['proof']
        start, duration = proof['start_s'], proof['duration_s']
        end = min(start+duration, commits[i+1]['time_s'] if i+1 < len(commits) else math.inf)
        coefficients = power_matrix(5) @ np.array(proof['controls_enu_m'])
        velocity = np.polynomial.polynomial.polyder(coefficients, axis=0)/duration
        acceleration = np.polynomial.polynomial.polyder(velocity, axis=0)/duration
        for t in np.arange(start, end, spec['curve_sample_period_s']):
            v = np.polynomial.polynomial.polyval((t-start)/duration, velocity)
            a = np.polynomial.polynomial.polyval((t-start)/duration, acceleration)
            speed2 = float(v[:2] @ v[:2])
            if speed2 >= spec['curve_minimum_speed_mps']**2:
                rate = float((v[0]*a[1]-v[1]*a[0])/speed2)
                turn_samples.append({'time_s': float(t), 'speed_mps': math.sqrt(speed2),
                                     'velocity_heading_rate_radps': rate})
    peak = max(turn_samples, key=lambda r: abs(r['velocity_heading_rate_radps']))
    return {'status': 'OFFLINE_SCREEN_COMPLETE', 'scope': spec['scope'],
            'candidate_maximum_command_rate_radps': max_rate,
            'candidate_maximum_command_acceleration_radps2': max_accel,
            'sampled_velocity_heading_peak': peak,
            'sampled_curve_points': len(turn_samples), 'gates': gates,
            'original_denials': [g for g in gates if g['actual_outcome'] == 'UNOBSERVED_PROBE'],
            'hypothetical_fov_only_covered_gates': sum(
                g['hypothetical_fov_only_covered'] for g in gates),
            'total_gates': len(gates),
            'rate_over_existing_yaw_gain_proxy_deg': math.degrees(
                max_rate/spec['existing_controller']['kp_att_yaw_per_s']),
            'proxy_scope': 'First-order steady yaw lag only; not a dynamic bound or flight gate.',
            'physical_flight_or_new_depth_validation': 'NOT_PERFORMED'}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output-root', type=Path, required=True)
    args = parser.parse_args()
    spec = read(SPEC)
    for name, digest in spec['dependencies'].items():
        assert sha(ROOT/name) == digest, name
    path = Path(spec['manifest'])
    for name, digest in spec['record_dependencies'].items():
        assert sha(path.parent/name) == digest, name
    output = args.output_root/('pillar-heading-screen-'+uuid.uuid4().hex)
    output.mkdir()
    (output/'protocol.json').write_bytes(SPEC.read_bytes())
    result = screen(path, spec)
    (output/'result.json').write_text(json.dumps(result, indent=2)+'\n', encoding='utf-8')
    print(output)
    print(json.dumps({k:v for k,v in result.items() if k != 'gates'}, indent=2))


if __name__ == '__main__':
    main()
