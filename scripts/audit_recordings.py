"""Audit actual rosbag contents and independently count recorded physical contacts."""
import argparse
import csv
import hashlib
import json
from pathlib import Path

import rosbag2_py
from ament_index_python.packages import get_package_share_directory
from rclpy.serialization import deserialize_message
from ros_gz_interfaces.msg import Contacts
import yaml
from warehouse_benchmark.metrics import CollisionEpisodes
import warehouse_benchmark


def sha(path):
    digest = hashlib.sha256()
    with path.open('rb') as stream:
        while chunk := stream.read(8*1024*1024):
            digest.update(chunk)
    return digest.hexdigest()


parser = argparse.ArgumentParser()
parser.add_argument('directory', type=Path)
parser.add_argument('--trial', help='Audit a single named trial for a smoke check')
args = parser.parse_args()
results = sorted(args.directory.glob('*/result.json'))
if args.trial:
    results = [p for p in results if p.parent.name == args.trial]
if not results:
    raise SystemExit('No actual result files to audit')
required = ['/clock', '/tf', '/tf_static', '/scan', '/odom', '/map', '/initialpose',
            '/amcl_pose', '/benchmark/ground_truth', '/benchmark/contacts',
            '/cmd_vel', '/navigate_to_pose/_action/status']
reports, hashes = [], {}
for result_path in results:
    trial = result_path.parent
    result = json.loads(result_path.read_text())
    item = dict(trial=trial.name, valid_mission=bool(result.get('valid')), passed=False)
    try:
        metadata_path = trial / 'bag/metadata.yaml'
        info = yaml.safe_load(metadata_path.read_text())['rosbag2_bagfile_information']
        counts = {t['topic_metadata']['name']: t['message_count'] for t in info['topics_with_message_count']}
        item['recorded_message_counts'] = counts
        hashes[str(result_path.relative_to(args.directory))] = sha(result_path)
        hashes[str(metadata_path.relative_to(args.directory))] = sha(metadata_path)
        for relative in info['relative_file_paths']:
            data_file = trial / 'bag' / relative
            hashes[str(data_file.relative_to(args.directory))] = sha(data_file)
        if not result.get('valid'):
            item.update(passed=True, note='Invalid attempt retained; no navigation performance audit claimed')
            reports.append(item)
            continue
        missing = [topic for topic in required if counts.get(topic, 0) == 0]
        if missing:
            raise RuntimeError('Required recorded streams missing: ' + ', '.join(missing))
        telemetry = trial / 'telemetry.csv'
        with telemetry.open() as stream:
            stamps = [float(row['sim_s']) for row in csv.DictReader(stream)]
        if not stamps:
            raise RuntimeError('No sampled truth telemetry for a valid mission')
        # Include a short edge allowance around the sampled mission window.
        lower, upper = min(stamps)-0.15, max(stamps)+0.15
        reader = rosbag2_py.SequentialReader()
        reader.open(rosbag2_py.StorageOptions(uri=str(trial / 'bag'), storage_id=info['storage_identifier']),
                    rosbag2_py.ConverterOptions(input_serialization_format='cdr', output_serialization_format='cdr'))
        reader.set_filter(rosbag2_py.StorageFilter(topics=['/benchmark/contacts']))
        episodes, messages, hit_names = CollisionEpisodes(), 0, set()
        while reader.has_next():
            topic, data, recorded_stamp = reader.read_next()
            msg = deserialize_message(data, Contacts)
            stamp = msg.header.stamp.sec + msg.header.stamp.nanosec/1e9
            if not lower <= stamp <= upper:
                continue
            messages += 1
            hit = False
            for contact in msg.contacts:
                names = (contact.collision1.name, contact.collision2.name)
                if not all(names):
                    raise RuntimeError('Recorded collision names missing')
                if any('ground_plane::' in name for name in names):
                    continue
                hit = True
                hit_names.update(names)
            episodes.update(stamp, hit)
        del reader
        item.update(audited_contact_messages=messages, recorded_nonfloor_names=sorted(hit_names),
                    offline_collision_episodes=episodes.count, online_collision_episodes=result['collision_count'])
        if not messages or episodes.count != result['collision_count']:
            raise RuntimeError('Recorded contact audit disagrees with online collision measurement')
        item['passed'] = True
    except Exception as exc:
        item['error'] = str(exc)
    reports.append(item)
manifest_path = args.directory / 'manifest.json'
manifest = json.loads(manifest_path.read_text())
control_checks = []
own = Path(get_package_share_directory('warehouse_benchmark'))
implementation = Path(warehouse_benchmark.__file__).parent
for leaf in ('assets.py', 'mission.py', 'metrics.py', 'suite.py'):
    key = 'implementation/' + leaf
    control_checks.append(dict(path=key, matches_collection=sha(implementation / leaf) == manifest['inputs_sha256'][key]))
for leaf in ('launch/warehouse.launch.py', 'worlds/layout.json', 'config/mission.json',
             'config/experiments.json', 'config/bag_qos.yaml'):
    key = 'warehouse_benchmark/' + leaf
    control_checks.append(dict(path=key, matches_collection=sha(own / leaf) == manifest['inputs_sha256'][key]))
hashes['manifest.json'] = sha(manifest_path)
report = dict(kind='recording_integrity_audit',
              passed=all(r['passed'] for r in reports) and all(c['matches_collection'] for c in control_checks),
              trials=reports, current_collection_control_checks=control_checks,
              script_sha256=sha(Path(__file__)), input_files_sha256=hashes,
              note='Contact audit uses recorded sensor timestamps and excludes physical floor support; invalid attempts stay explicit.')
name = 'recording_audit' + ('_' + args.trial if args.trial else '') + '.json'
(args.directory / name).write_text(json.dumps(report, indent=2))
print(json.dumps(dict(passed=report['passed'], audited_trials=len(reports), output=name)))
raise SystemExit(0 if report['passed'] else 1)
