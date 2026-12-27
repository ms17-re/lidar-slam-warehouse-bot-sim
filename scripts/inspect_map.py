"""Plot an actual saved occupancy map against the fixed warehouse alignment."""
import argparse
import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Circle, Rectangle
import numpy as np
from PIL import Image
from scipy.spatial import cKDTree
import yaml

root = Path(__file__).resolve().parents[1]
parser = argparse.ArgumentParser()
parser.add_argument('map', type=Path)
args = parser.parse_args()
config = yaml.safe_load(args.map.read_text())
grid = np.asarray(Image.open(args.map.parent / config['image']).convert('L'))
resolution = config['resolution']
mx, my, a = config['origin']
if abs(a) > 1e-6:
    raise SystemExit('This fixed-alignment inspection expects an unrotated saved grid')
mission = json.loads((root / 'src/warehouse_benchmark/config/mission.json').read_text())
layout = json.loads((root / 'src/warehouse_benchmark/worlds/layout.json').read_text())
ox, oy, heading = mission['map_origin_world']
if heading != 0:
    raise SystemExit('Update the overlay for a rotated fixed map/world alignment')
occupied = (255-grid.astype(float))/255 > config['occupied_thresh']
rows, cols = np.where(occupied)
if not len(rows):
    raise SystemExit('Saved map has no occupied cells')
points = np.column_stack((mx+(cols+0.5)*resolution,
                          my+(grid.shape[0]-rows-0.5)*resolution))
tree = cKDTree(points)
fig, ax = plt.subplots(figsize=(10, 8))
ax.imshow(grid, cmap='gray', vmin=0, vmax=255, origin='upper',
          extent=(mx, mx+grid.shape[1]*resolution, my, my+grid.shape[0]*resolution))
landmarks = []
for index, (x, y, width, depth, height) in enumerate(layout['boxes']):
    x, y = x-ox, y-oy
    ax.add_patch(Rectangle((x-width/2, y-depth/2), width, depth,
                           fill=False, edgecolor='tab:blue', linewidth=1.2,
                           label='Expected warehouse geometry' if index == 0 else None))
    samples = []
    for t in np.linspace(-0.5, 0.5, 30):
        samples.extend([(x+t*width, y-depth/2), (x+t*width, y+depth/2),
                        (x-width/2, y+t*depth), (x+width/2, y+t*depth)])
    distances, _ = tree.query(samples)
    landmarks.append(dict(box=index, median_distance_to_occupied_m=float(np.median(distances)),
                          p95_distance_to_occupied_m=float(np.quantile(distances, 0.95))))
goals = []
for item in mission['goals']:
    x, y, yaw = item['pose']
    col, row = int((x-mx)/resolution), grid.shape[0]-1-int((y-my)/resolution)
    inside = 0 <= row < grid.shape[0] and 0 <= col < grid.shape[1]
    value = int(grid[row, col]) if inside else None
    free = inside and (255-value)/255 < config['free_thresh']
    distance, _ = tree.query([x, y])
    goals.append(dict(name=item['name'], center_free=bool(free),
                      nearest_occupied_m=float(distance), gray_value=value))
    ax.add_patch(Circle((x, y), 0.22, fill=False, edgecolor='tab:green' if free else 'tab:red'))
    ax.annotate(item['name'], (x, y), xytext=(5, 6), textcoords='offset points', color='tab:green' if free else 'tab:red')
ax.set(xlabel='Map X (m)', ylabel='Map Y (m)', title='Saved SLAM map and fixed warehouse geometry (no fitted alignment)')
ax.set_aspect('equal')
ax.legend(loc='upper right')
fig.tight_layout()
fig.savefig(args.map.with_suffix('.inspection.png'), dpi=150)
plt.close(fig)
report = dict(resolution_m=resolution, width_cells=grid.shape[1], height_cells=grid.shape[0],
              grid_origin=config['origin'], fixed_map_origin_world=mission['map_origin_world'],
              goals=goals, geometry_checks=landmarks,
              note='Geometry proximity is diagnostic; inspect coverage and the overlay before registration.')
args.map.with_suffix('.inspection.json').write_text(json.dumps(report, indent=2))
print(json.dumps(report, indent=2))
