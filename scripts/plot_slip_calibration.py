"""Plot recorded traction probes, with input hashes; never synthesize samples."""
import argparse
import csv
import hashlib
import json
import subprocess
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

p = argparse.ArgumentParser()
p.add_argument('--output', required=True, type=Path)
p.add_argument('probes', nargs='+', type=Path)
args = p.parse_args()
args.output.mkdir(parents=True, exist_ok=False)
rows, hashes = [], {}
fig, axes = plt.subplots(len(args.probes), 2, figsize=(11, 3*len(args.probes)), squeeze=False)
for index, directory in enumerate(args.probes):
    report = json.loads((directory / 'calibration.json').read_text())
    if not report['valid']:
        raise ValueError(f'Invalid calibration: {directory}')
    data = np.genfromtxt(directory / 'probe.csv', delimiter=',', names=True)
    t = data['sim_s']-data['sim_s'][0]
    truth = np.hypot(data['truth_x']-data['truth_x'][0], data['truth_y']-data['truth_y'][0])
    odo = np.hypot(data['odom_x']-data['odom_x'][0], data['odom_y']-data['odom_y'][0])
    for ax, a, b, ylabel in [(axes[index, 0], truth, odo, 'Start-relative distance (m)'),
            (axes[index, 1], np.unwrap(data['truth_yaw'])-data['truth_yaw'][0],
             np.unwrap(data['odom_yaw'])-data['odom_yaw'][0], 'Heading change (rad)')]:
        ax.plot(t, a, label='Simulator truth')
        ax.plot(t, b, '--', label='Wheel odometry')
        ax.set(title=f'Wheel friction: {report["wheel_friction"]}', xlabel='Simulation seconds', ylabel=ylabel)
        ax.grid(alpha=.2)
        ax.legend()
    rows.append({k: report[k] for k in ('wheel_friction', 'seed', 'truth_path_m', 'odom_path_m',
        'displacement_disagreement_m', 'truth_heading_change_rad', 'odom_heading_change_rad',
        'heading_disagreement_rad', 'collision_count')})
    for path in [directory/'probe.csv', directory/'calibration.json', *sorted((directory/'generated').glob('*'))]:
        if path.is_file():
            hashes[str(path)] = hashlib.sha256(path.read_bytes()).hexdigest()
fig.suptitle('Recorded fixed-command traction checks (one seed each; diagnostic, not delivery missions)')
fig.tight_layout(rect=(0, 0, 1, .96))
fig.savefig(args.output/'calibration.png', dpi=150)
plt.close(fig)
with (args.output/'calibration.csv').open('w', newline='') as f:
    writer = csv.DictWriter(f, fieldnames=list(rows[0]))
    writer.writeheader()
    writer.writerows(rows)
(args.output/'calibration.json').write_text(json.dumps(rows, indent=2))
(args.output/'manifest.json').write_text(json.dumps(dict(input_sha256=hashes,
    analysis_script_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
    note='Package snapshot taken during the same session after calibration; not an independently captured per-probe lock.'), indent=2))
(args.output/'packages_snapshot.tsv').write_text(subprocess.check_output(
    ['dpkg-query', '-W', '-f=${Package}\t${Version}\n'], text=True))
