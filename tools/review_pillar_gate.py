"""Post-flight FOV diagnosis and plots; never changes flight acceptance or data."""

import argparse
import csv
import hashlib
import json
import sys
from pathlib import Path

import numpy as np

from core.contracts.depth_measurement import calibration
from core.state import rotation_from_quaternion
from navigation.free_volume import balls_in_view


def read(path):
    return json.loads(path.read_text(encoding='utf-8'))


def records(path):
    return [json.loads(line) for line in path.read_text(encoding='utf-8').splitlines()]


def diagnose(path, manifest, result):
    events = records(path.with_name('events.jsonl'))
    frames = {r['packet']['sequence']: r for r in records(path.with_name('front-depth.jsonl'))}
    protocol = manifest['known_map_protocol']
    settings = protocol['sensor'] | protocol['forward_experiment']['settings']['camera']
    bounds = calibration(settings)[:4]
    proofs = {e['proof']['certificate_sha256']: e['proof'] for e in events
              if e['kind'] == 'curve_plan_committed'}
    denied = []
    for event in events:
        if event['kind'] != 'front_depth_gate' or event['outcome'] != 'UNOBSERVED_PROBE':
            continue
        frame = frames[event['frame_sequence']]
        rotation = rotation_from_quaternion(np.array(frame['attitude_wxyz']))
        local = (np.array(event['probe_center_enu_m'])-frame['position_enu_m']) @ rotation
        radius = event['probe_radius_with_pose_margin_m']
        ul, uh, vl, vh = bounds
        x, y, z = local
        distances = [x]
        for coordinate, low, high in ((y, ul.min(), uh.max()), (z, vl.min(), vh.max())):
            distances.extend([(coordinate-low*x)/np.sqrt(1+low*low),
                              (high*x-coordinate)/np.sqrt(1+high*high)])
        visible = balls_in_view(local[None, :], np.array([radius]),
                                np.array(frame['packet']['free_radius_m']), *bounds)[0]
        unlimited = balls_in_view(local[None, :], np.array([radius]),
                                  np.full(len(ul), 1e6), *bounds)[0]
        assert not visible
        prior = proofs[event['prior_certificate_sha256']]
        hold = next(h for h in result['cruise_holds']['holds'] if h['start_s'] > event['time_s'])
        denied.append({
            'time_s': event['time_s'], 'frame_sequence': event['frame_sequence'],
            'capture_age_s': event['capture_age_s'], 'probe_body_xyz_m': local.tolist(),
            'probe_horizontal_angle_deg': float(np.degrees(np.arctan2(y, x))),
            'camera_horizontal_half_fov_deg': settings['horizontal_fov_deg']/2,
            'minimum_fov_plane_distance_m': float(min(distances)),
            'required_probe_radius_m': radius,
            'probe_visible_with_recorded_depth': bool(visible),
            'probe_visible_with_unlimited_depth': bool(unlimited),
            'time_remains_after_reaction_s': prior['start_s']+prior['duration_s']
                                           -event['time_s']-event['reaction_s'],
            'following_hold': hold,
        })
    return {'scope': 'POST_FLIGHT_DIAGNOSTIC_ONLY', 'front_denials': denied}


def plot(path, manifest, result, spec, destination):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.patches import Rectangle

    columns = ['state_time_s']+[f'position_{a}_world_m' for a in 'xyz']
    columns += [f'velocity_{a}_world_mps' for a in 'xyz']
    columns += [f'reference_position_{a}_world_m' for a in 'xyz']
    with path.with_name('trajectory.csv').open(newline='') as stream:
        data = np.array([[float(row[k]) for k in columns] for row in csv.DictReader(stream)])
    transitions = manifest['observed_navigation']['mission']['transitions']
    begin = next(e['time_s'] for e in transitions if e['to'] == 'NAVIGATE')
    end = max(e['time_s'] for e in transitions if e['from'] == 'NAVIGATE')
    data = data[(data[:, 0] >= begin) & (data[:, 0] <= end)]
    # Display every 10th physical sample; metrics use the complete original data.
    display = data[::10]
    fig, (top, bottom) = plt.subplots(2, 1, figsize=(11, 8), constrained_layout=True,
                                     gridspec_kw={'height_ratios': [1.5, 1]})
    obstacle_label, envelope_label = 'Obstacle cross-section', '1.2 m planning envelope'
    for box in spec['case']['obstacles']:
        low, high = np.array(box['min_enu_m']), np.array(box['max_enu_m'])
        if low[2] <= 2.5 <= high[2]:
            size = high-low
            top.add_patch(Rectangle(low[:2], size[0], size[1], color='#656b72',
                                    label=obstacle_label))
            top.add_patch(Rectangle(low[:2]-1.2, size[0]+2.4, size[1]+2.4,
                                    fill=False, linestyle=':', color='#8c939a',
                                    label=envelope_label))
            obstacle_label = envelope_label = None
    top.plot(display[:, 1], display[:, 2], color='#0072b2', lw=2.6,
             label='Physical trajectory')
    top.plot(display[:, 7], display[:, 8], color='#333333', lw=1, ls='--',
             label='Selected reference')
    top.scatter([-5, 6], [0, 0], marker='s', color='#333333', s=25)
    top.text(-5, .3, 'Start', ha='center')
    top.text(6, .3, 'Goal', ha='center')
    top.annotate('4 m opening', xy=(3, 1.5), xytext=(4.4, 2.1),
                 arrowprops={'arrowstyle': '->', 'color': '#333333'})
    for i, hold in enumerate(result['cruise_holds']['holds'], 1):
        pos = data[np.argmin(abs(data[:, 0]-hold['start_s'])), 1:3]
        top.scatter(*pos, color='#d55e00', marker='x', s=70)
        top.annotate(f'Stop {i}: 3 s', xy=pos, xytext=(pos[0]-.9, pos[1]-.65),
                     arrowprops={'arrowstyle': '-', 'color': '#d55e00'})
    top.set(xlim=(-5.7, 6.7), ylim=(-3.6, 3.6), xlabel='East x (m)', ylabel='North y (m)',
            title='Observed-only pillar / wide-opening flight — horizontal section at z = 2.5 m')
    top.set_aspect('equal')
    top.legend(loc='upper left', fontsize=8, framealpha=.95)
    speed = np.linalg.norm(display[:, 4:7], axis=1)
    bottom.plot(display[:, 0], speed, color='#0072b2', lw=1.6, label='Physical speed')
    bottom.axhline(.5, color='#555555', ls='--', lw=1, label='Reference speed limit: 0.5 m/s')
    for i, hold in enumerate(result['cruise_holds']['holds']):
        bottom.axvspan(hold['start_s'], hold['start_s']+hold['duration_s'], color='#d55e00',
                       alpha=.18, label='Intermediate hover' if i == 0 else None)
    crossing = result['crossing']
    bottom.scatter(crossing['time_s'], crossing['speed_mps'], color='#009e73', zorder=3)
    bottom.annotate(f"Wall crossing: {crossing['speed_mps']:.3f} m/s",
                    xy=(crossing['time_s'], crossing['speed_mps']), xytext=(58, .41),
                    arrowprops={'arrowstyle': '->', 'color': '#009e73'})
    bottom.set(xlim=(begin, end), ylim=(0, .56), xlabel='Simulation time (s)',
               ylabel='Speed (m/s)', title='Navigation phase; fixed physical time scale')
    bottom.legend(loc='lower right', fontsize=8)
    for ax in (top, bottom):
        ax.grid(alpha=.16)
    fig.savefig(destination/'trajectory-and-speed.png', dpi=160, facecolor='white')
    fig.savefig(destination/'trajectory-and-speed.svg', facecolor='white')
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--run', type=Path, required=True)
    parser.add_argument('--plot-deps', type=Path)
    args = parser.parse_args()
    if args.plot_deps:
        # Optional plotting packages live outside the formal simulation environment.
        sys.path.insert(0, str(args.plot_deps))
    result = read(args.run/'result.json')
    assert result['status'] == 'PASS'
    path = Path(result['manifest'])
    manifest, spec = read(path), read(args.run/'protocol.json')
    output = args.run/'review'
    output.mkdir()
    report = diagnose(path, manifest, result)
    inputs = [path, args.run/'result.json', args.run/'protocol.json',
              path.with_name('events.jsonl'), path.with_name('front-depth.jsonl'),
              path.with_name('trajectory.csv'), Path(__file__)]
    report['input_sha256'] = {str(p): hashlib.sha256(p.read_bytes()).hexdigest() for p in inputs}
    (output/'diagnosis.json').write_text(json.dumps(report, indent=2)+'\n', encoding='utf-8')
    plot(path, manifest, result, spec, output)
    print(json.dumps(report['front_denials'], indent=2))
    print(output)


if __name__ == '__main__':
    main()
