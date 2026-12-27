"""Plot recorded truth paths on the frozen reference map; no generated trial data."""
import argparse
import csv
import hashlib
import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from PIL import Image
import yaml

parser = argparse.ArgumentParser()
parser.add_argument('directory', type=Path)
args = parser.parse_args()
config = json.loads((args.directory / 'experiments.json').read_text())
mission = json.loads((args.directory / 'mission.json').read_text())
reference = args.directory / 'reference_map/warehouse.yaml'
map_config = yaml.safe_load(reference.read_text())
grid = np.asarray(Image.open(reference.parent / map_config['image']))
mx, my, angle = map_config['origin']
if abs(angle) > 1e-6:
    raise SystemExit('The path plotting helper expects an unrotated saved grid')
res = map_config['resolution']
conditions = [c['name'] for c in config['conditions']
              if any(args.directory.glob(c['name'] + '_seed*/result.json'))]
if not conditions:
    raise SystemExit('No recorded mission results; no trajectory plot created')
columns = min(2, len(conditions))
rows = (len(conditions)+columns-1)//columns
fig, axes = plt.subplots(rows, columns, figsize=(6*columns, 5*rows), squeeze=False)
colors = {seed: plt.get_cmap('tab10')(i % 10) for i, seed in enumerate(config['seeds'])}
hashes, legend = {}, {}
for ax, name in zip(axes.flat, conditions):
    ax.imshow(grid, cmap='gray', vmin=0, vmax=255, origin='upper',
              extent=(mx, mx+grid.shape[1]*res, my, my+grid.shape[0]*res))
    valid = 0
    for seed in config['seeds']:
        trial = args.directory / f'{name}_seed{seed}'
        if not (trial / 'result.json').is_file():
            continue
        result = json.loads((trial / 'result.json').read_text())
        hashes[str((trial / 'result.json').relative_to(args.directory))] = hashlib.sha256((trial / 'result.json').read_bytes()).hexdigest()
        telemetry = trial / 'telemetry.csv'
        if not result.get('valid') or not telemetry.is_file():
            continue
        with telemetry.open() as stream:
            points = [(float(r['truth_x']), float(r['truth_y'])) for r in csv.DictReader(stream)]
        if not points:
            continue
        valid += 1
        x, y = zip(*points)
        line, = ax.plot(x, y, color=colors[seed], alpha=0.8, linewidth=1,
                        linestyle='-' if result['success'] else '--', label=f'seed {seed}')
        legend.setdefault(seed, line)
        hashes[str(telemetry.relative_to(args.directory))] = hashlib.sha256(telemetry.read_bytes()).hexdigest()
    for item in mission['goals']:
        x, y, _ = item['pose']
        ax.plot(x, y, 'kx', markersize=5)
    ax.set(title=f'{name}: {valid} valid recorded paths', xlabel='Map X (m)', ylabel='Map Y (m)')
    ax.set_aspect('equal')
for ax in list(axes.flat)[len(conditions):]:
    ax.axis('off')
fig.suptitle('Ground-truth mission paths on the frozen map; dashed = failed mission\nCrates added in density trials are absent from this map background', fontsize=11)
fig.legend(list(legend.values()), [f'seed {s}' for s in legend], loc='lower center', ncol=5)
fig.tight_layout(rect=(0, 0.045, 1, 0.94))
fig.savefig(args.directory / 'truth_paths.png', dpi=150)
plt.close(fig)
for source in (reference, reference.parent / map_config['image'], args.directory / 'mission.json',
               args.directory / 'experiments.json', args.directory / 'manifest.json'):
    hashes[str(source.relative_to(args.directory))] = hashlib.sha256(source.read_bytes()).hexdigest()
(args.directory / 'truth_paths_manifest.json').write_text(json.dumps(dict(
    plot_script_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
    input_files_sha256=hashes), indent=2))
