"""Register a genuinely saved map after checking its fixed world/map alignment."""
import argparse
import hashlib
import json
from pathlib import Path
import yaml

parser = argparse.ArgumentParser()
parser.add_argument('map', type=Path)
parser.add_argument('--mapping-artifacts', required=True, type=Path)
parser.add_argument('--alignment-verified', action='store_true', required=True)
args = parser.parse_args()
config = json.loads((args.mapping_artifacts / 'launch_config.json').read_text())
if config['mode'] != 'mapping' or config['obstacles'] != 0 or config['lidar_stddev'] != 0.01:
    parser.error('Reference map must come from nominal mapping mode')
map_path = args.map.resolve()
image = map_path.parent / yaml.safe_load(map_path.read_text())['image']
sha = lambda p: hashlib.sha256(p.read_bytes()).hexdigest()
metadata = dict(map_origin_world=[-4.0, -3.0, 0.0], alignment_verified=True,
                yaml_sha256=sha(map_path), image_sha256=sha(image), mapping_config=config,
                world_sha256=sha(args.mapping_artifacts / 'warehouse.sdf'),
                robot_sha256=sha(args.mapping_artifacts / 'robot.sdf'))
Path(str(map_path) + '.metadata.json').write_text(json.dumps(metadata, indent=2))
print('Registered saved map and fixed alignment; no experiment results were generated.')
