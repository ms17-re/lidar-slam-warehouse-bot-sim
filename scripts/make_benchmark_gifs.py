"""Animate recorded telemetry only: these are data replays, not Gazebo video."""
import argparse
import hashlib
import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from PIL import Image
import yaml


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--dataset', required=True, type=Path)
    parser.add_argument('--output', required=True, type=Path)
    parser.add_argument('--seed', type=int, default=22)
    parser.add_argument('--calibration', nargs=3, type=Path)
    args = parser.parse_args()
    out = args.output.resolve()
    out.mkdir(parents=True, exist_ok=False)
    inputs = {}

    def track(path):
        inputs[str(path.resolve())] = hashlib.sha256(path.read_bytes()).hexdigest()
        return path

    def read(path):
        return json.loads(track(path).read_text())

    def capture(fig):
        fig.canvas.draw()
        rgb = np.asarray(fig.canvas.buffer_rgba())[:, :, :3]
        return Image.fromarray(rgb).convert('P', palette=Image.Palette.ADAPTIVE, colors=128)

    def save(frames, name):
        # Hold the final outcome for two seconds. Frame delays are GIF-compatible.
        frames[0].save(out/name, save_all=True, append_images=frames[1:],
            duration=[100]*(len(frames)-1)+[2100], loop=0, optimize=False)

    config = read(args.dataset/'experiments.json')
    mission = read(args.dataset/'mission.json')
    track(args.dataset/'manifest.json')
    reference = track(args.dataset/'reference_map/warehouse.yaml')
    map_config = yaml.safe_load(reference.read_text())
    if abs(map_config['origin'][2]) > 1e-6:
        raise ValueError('Replay requires an unrotated reference grid')
    grid = np.asarray(Image.open(track(reference.parent/map_config['image'])))
    mx, my, _ = map_config['origin']
    res = map_config['resolution']
    extent = (mx, mx+grid.shape[1]*res, my, my+grid.shape[0]*res)
    conditions = config['conditions']
    if any(c['obstacles'] for c in conditions):
        raise ValueError('This fixed-map replay requires zero added obstacles')
    fig, axes = plt.subplots(1, len(conditions), figsize=(12, 5), squeeze=False)
    fig.subplots_adjust(left=.05, right=.99, bottom=.16, top=.78, wspace=.2)
    title = fig.suptitle('', fontsize=13)
    tracks = []
    for ax, condition in zip(axes.flat, conditions):
        trial = args.dataset/f'{condition["name"]}_seed{args.seed}'
        result = read(trial/'result.json')
        if not result['valid']:
            raise ValueError(f'Seed must have valid telemetry in every condition: {trial}')
        data = np.genfromtxt(track(trial/'telemetry.csv'), delimiter=',', names=True)
        if len(data) < 2 or not np.all(np.diff(data['sim_s']) > 0):
            raise ValueError('Insufficient or nonmonotonic recorded telemetry')
        elapsed = data['sim_s']-data['sim_s'][0]
        ax.imshow(grid, cmap='gray', vmin=0, vmax=255, origin='upper', extent=extent)
        for goal in mission['goals']:
            ax.plot(*goal['pose'][:2], 'kx', markersize=5)
        ax.set(xlim=extent[:2], ylim=extent[2:], xlabel='Map X (m)', ylabel='Map Y (m)',
               title='Nominal traction' if condition['name'] == 'baseline' else
                     f'Wheel friction {condition["wheel_friction"]}')
        ax.set_aspect('equal')
        truth, = ax.plot([], [], color='#007c91', lw=2, label='Simulator truth')
        estimate, = ax.plot([], [], color='#c05c00', lw=1.5, ls='--', label='Localization estimate')
        arrow = ax.quiver([0], [0], [0], [0], color='#007c91', angles='xy',
                          scale_units='xy', scale=1, width=.012)
        marker, = ax.plot([], [], 'o', color='#c05c00', markersize=4)
        status = ax.text(.02, -.23, '', transform=ax.transAxes, fontsize=9)
        tracks.append((data, elapsed, result, truth, estimate, arrow, marker, status))
    handles, labels = axes.flat[0].get_legend_handles_labels()
    fig.legend(handles, labels, loc='lower center', ncol=2, bbox_to_anchor=(.5, .005))
    end = max(t[1][-1] for t in tracks)
    frames = []
    for sec in np.append(np.arange(0, end, .8), end):
        title.set_text(f'Recorded wheel-slip missions | seed {args.seed} | elapsed {sec:.1f} sim s | 8x playback\n'
                       'Telemetry replay on the saved map; not a Gazebo screen recording')
        for data, elapsed, result, truth, estimate, arrow, marker, status in tracks:
            i = max(0, int(np.searchsorted(elapsed, sec, side='right')-1))
            truth.set_data(data['truth_x'][:i+1], data['truth_y'][:i+1])
            estimate.set_data(data['estimate_x'][:i+1], data['estimate_y'][:i+1])
            arrow.set_offsets([[data['truth_x'][i], data['truth_y'][i]]])
            arrow.set_UVC([.45*np.cos(data['truth_yaw'][i])], [.45*np.sin(data['truth_yaw'][i])])
            marker.set_data([data['estimate_x'][i]], [data['estimate_y'][i]])
            stopped = sec >= elapsed[-1]
            outcome = 'succeeded' if result['success'] else result['goals'][-1]['outcome']
            status.set_text((f'STOPPED: {outcome}' if stopped else 'Running') +
                f'\nRecorded mission: {result["travel_time_s"]:.1f} sim s; contacts: {result["collision_count"]}')
        frames.append(capture(fig))
    save(frames, 'wheel_slip_missions.gif')
    plt.close(fig)
    del frames

    if args.calibration:
        fig, axes = plt.subplots(1, 2, figsize=(10, 4.5))
        fig.subplots_adjust(left=.09, right=.98, bottom=.22, top=.73, wspace=.27)
        colors = ['#007c91', '#c05c00', '#852ea5']
        lines = []
        for directory, color in zip(args.calibration, colors):
            report = read(directory/'calibration.json')
            if not report['valid']:
                raise ValueError('Invalid calibration')
            data = np.genfromtxt(track(directory/'probe.csv'), delimiter=',', names=True)
            elapsed = data['sim_s']-data['sim_s'][0]
            distance = np.hypot(data['truth_x']-data['truth_x'][0], data['truth_y']-data['truth_y'][0])
            heading = np.unwrap(data['truth_yaw'])-data['truth_yaw'][0]
            for ax, values in zip(axes, (distance, heading)):
                line, = ax.plot([], [], color=color, lw=2, label=f'Friction {report["wheel_friction"]}')
                lines.append((line, elapsed, values))
        # Command schedule is identical; show nominal wheel-odometry reference.
        nominal = np.genfromtxt(args.calibration[0]/'probe.csv', delimiter=',', names=True)
        elapsed = nominal['sim_s']-nominal['sim_s'][0]
        for ax, values in zip(axes, (np.hypot(nominal['odom_x']-nominal['odom_x'][0],
                nominal['odom_y']-nominal['odom_y'][0]), np.unwrap(nominal['odom_yaw'])-nominal['odom_yaw'][0])):
            line, = ax.plot([], [], 'k--', label='Nominal wheel odometry')
            lines.append((line, elapsed, values))
        for ax, label in zip(axes, ('Start-relative truth distance (m)', 'Truth heading change (rad)')):
            ax.set(xlim=(0, 12.2), ylim=(-.06, 1.75), xlabel='Elapsed simulation seconds', ylabel=label)
            ax.grid(alpha=.2)
        fig.legend(*axes[0].get_legend_handles_labels(), loc='lower center', ncol=2)
        title = fig.suptitle('')
        frames = []
        end = min(t[-1] for _, t, _ in lines)
        for sec in np.append(np.arange(0, end, .1), end):
            title.set_text(f'Recorded fixed-command traction checks | elapsed {sec:.1f} sim s | 1x playback\n'
                'Four straight pulses, then a turn; one diagnostic trial per setting')
            for line, elapsed, values in lines:
                i = max(1, int(np.searchsorted(elapsed, sec, side='right')))
                line.set_data(elapsed[:i], values[:i])
            frames.append(capture(fig))
        save(frames, 'wheel_slip_calibration.gif')
        plt.close(fig)
    (out/'gif_manifest.json').write_text(json.dumps(dict(
        kind='recorded_telemetry_animation', seed=args.seed,
        selection='Seed 22: valid in all conditions, includes a collision; illustrative, not an aggregate.',
        mission_playback_speed=8, calibration_playback_speed=1, fps=10,
        timing='Elapsed from each first recorded telemetry sample; ended trials hold their final pose. No new simulation.',
        script_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
        inputs_sha256=inputs,
        outputs_sha256={p.name: hashlib.sha256(p.read_bytes()).hexdigest() for p in out.glob('*.gif')}
    ), indent=2))
    print(out)


if __name__ == '__main__':
    main()
