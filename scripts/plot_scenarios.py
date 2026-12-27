"""Show actual archived SDF scenarios for one seed, not synthetic result data."""
import argparse
import hashlib
import json
import xml.etree.ElementTree as ET
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Patch, Rectangle

parser = argparse.ArgumentParser()
parser.add_argument('directory', type=Path)
parser.add_argument('--seed', type=int, default=11)
args = parser.parse_args()
config = json.loads((args.directory / 'experiments.json').read_text())
mission = json.loads((args.directory / 'mission.json').read_text())
ox, oy, angle = mission['map_origin_world']
if angle != 0:
    raise SystemExit('Update scenario plotting for a rotated fixed alignment')
conditions = [c for c in config['conditions'] if
              (args.directory / f'{c["name"]}_seed{args.seed}/generated/warehouse.sdf').exists()]
if not conditions:
    raise SystemExit('No actual generated scenarios found')
columns = min(3, len(conditions))
rows = (len(conditions)+columns-1)//columns
fig, axes = plt.subplots(rows, columns, figsize=(5*columns, 4.5*rows), squeeze=False)
hashes = {}
for ax, condition in zip(axes.flat, conditions):
    source = args.directory / f'{condition["name"]}_seed{args.seed}/generated/warehouse.sdf'
    hashes[str(source.relative_to(args.directory))] = hashlib.sha256(source.read_bytes()).hexdigest()
    for model in ET.parse(source).findall('./world/model'):
        size = model.find('./link/collision/geometry/box/size')
        if size is None:
            continue
        x, y, z, roll, pitch, yaw = map(float, model.findtext('pose').split())
        width, depth, height = map(float, size.text.split())
        if any(abs(v) > 1e-6 for v in (roll, pitch, yaw)):
            raise SystemExit('Scenario contains a rotated box; extend plotting before use')
        added = model.get('name').startswith('added_')
        ax.add_patch(Rectangle((x-ox-width/2, y-oy-depth/2), width, depth,
                               facecolor='tab:orange' if added else '0.65', edgecolor='0.2'))
    for goal in mission['goals']:
        x, y, yaw = goal['pose']
        ax.plot(x, y, 'gx', markersize=5)
    ax.set(xlim=(-1.3, 9.3), ylim=(-1.3, 7.3), xlabel='Map X (m)', ylabel='Map Y (m)',
           title=f'{condition["name"]}: noise sigma {condition["lidar_stddev"]} m, {condition["obstacles"]} crates')
    ax.set_aspect('equal')
for ax in list(axes.flat)[len(conditions):]:
    ax.axis('off')
fig.suptitle(f'Actual generated worlds, seed {args.seed}; frozen reference map excludes orange crates', fontsize=12)
fig.legend(handles=[Patch(facecolor='0.65', label='Original warehouse geometry'),
                    Patch(facecolor='tab:orange', label='Added crates, absent from saved map')],
           loc='lower center', ncol=2)
fig.tight_layout(rect=(0, 0.08, 1, 0.94), h_pad=3.5, w_pad=2.0)
fig.savefig(args.directory / 'scenario_layouts.png', dpi=150)
plt.close(fig)
for source in (args.directory / 'mission.json', args.directory / 'experiments.json'):
    hashes[str(source.relative_to(args.directory))] = hashlib.sha256(source.read_bytes()).hexdigest()
(args.directory / 'scenario_layouts_manifest.json').write_text(json.dumps(dict(
    kind='archived_configuration_visualization', seed=args.seed,
    script_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
    input_files_sha256=hashes), indent=2))
