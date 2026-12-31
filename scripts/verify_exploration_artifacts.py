"""Post-run audit of resets, frozen control code, recordings and measured attempts."""
import argparse
import hashlib
import json
import tempfile
from pathlib import Path
import yaml
from ament_index_python.packages import get_package_share_directory as share
from warehouse_benchmark.assets import make_world,instrument_robot

def sha(path):return hashlib.sha256(Path(path).read_bytes()).hexdigest()

def main():
    p=argparse.ArgumentParser()
    p.add_argument('study',type=Path);p.add_argument('--output',required=True,type=Path)
    args=p.parse_args();root=Path(__file__).resolve().parents[1]
    registration=json.loads((root/'maps/warehouse.yaml.metadata.json').read_text())
    with tempfile.TemporaryDirectory(dir=root/'artifacts',prefix='exploration_regression_') as temporary:
        folder=Path(temporary)
        make_world(root/'src/warehouse_benchmark/worlds/layout.json',folder/'world.sdf',0,
                   registration['mapping_config']['seed'])
        instrument_robot(Path(share('nav2_minimal_tb3_sim'))/'urdf/gz_waffle.sdf.xacro',folder/'robot.sdf',.01)
        assert sha(folder/'world.sdf')==registration['world_sha256'],'Original world changed'
        assert sha(folder/'robot.sdf')==registration['robot_sha256'],'Original robot changed'
    test=args.study/'test'
    manifest=json.loads((test/'manifest.json').read_text())
    frozen={}
    for module in ('frontiers','explorer','goal_state','learning','ros_support','layouts','coverage','evaluator','campaign'):
        path=root/f'src/warehouse_exploration/warehouse_exploration/{module}.py'
        expected=manifest['inputs_sha256'][f'warehouse_exploration/implementation/{module}.py']
        frozen[module]=sha(path)==expected
    assert all(frozen.values()),'Runtime control/evaluation code changed during testing'
    expected=json.loads((test/'expected_episodes.json').read_text())
    results=json.loads((test/'campaign_results.json').read_text())
    observed={(r['family'],r['layout_seed'],r['simulation_seed'],r['policy']) for r in results}
    assert observed=={tuple(r) for r in expected},'Incomplete or duplicate trial set'
    assert len(results)==len(expected),'Duplicate trial records'
    generated={};recordings=[]
    required={'/clock','/map','/scan','/tf','/tf_static','/benchmark/ground_truth',
              '/benchmark/contacts','/exploration/events'}
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from std_msgs.msg import String
    for result in results:
        folder=test/result['episode_id']
        if not result.get('valid'):
            recordings.append(dict(episode=result['episode_id'],passed=False,infrastructure_invalid=True,error=result.get('error')))
            continue
        key=(result['family'],result['layout_seed'],result['simulation_seed'])
        hashes={name:sha(folder/'generated'/name) for name in ('warehouse.sdf','robot.sdf','exploration_nav2.yaml')}
        if key in generated:assert hashes==generated[key],'Policies did not use identical generated assets'
        generated[key]=hashes
        if result['policy']=='learned':
            assert sha(test/'policy.json')==sha(args.study/'model/policy.json'),'Model changed'
        bag=folder/'bag'
        metadata=yaml.safe_load((bag/'metadata.yaml').read_text())['rosbag2_bagfile_information']
        counts={r['topic_metadata']['name']:r['message_count'] for r in metadata['topics_with_message_count']}
        missing=[name for name in required if not counts.get(name)]
        events=[]
        reader=rosbag2_py.SequentialReader()
        reader.open(rosbag2_py.StorageOptions(uri=str(bag),storage_id=metadata['storage_identifier']),
                    rosbag2_py.ConverterOptions('',''))
        reader.set_filter(rosbag2_py.StorageFilter(topics=['/exploration/events']))
        while reader.has_next():
            _,data,_=reader.read_next()
            events.append(json.loads(deserialize_message(data,String).data)['kind'])
        okay=not missing and events.count('episode_start')==1 and events.count('episode_end')==1
        recordings.append(dict(episode=result['episode_id'],passed=okay,missing_topics=missing,
            episode_start_events=events.count('episode_start'),episode_end_events=events.count('episode_end'),
            message_counts=counts,files_sha256={path.name:sha(path) for path in bag.iterdir() if path.is_file()}))
    report=dict(original_map_registered_world_and_robot_unchanged=True,frozen_runtime_modules=frozen,
        expected_attempts=len(expected),recorded_attempts=len(results),valid=sum(r['valid'] for r in results),
        matched_conditions=len(generated),identical_assets_across_policies=True,
        recording_checks_passed=bool([r for r in recordings if not r.get('infrastructure_invalid')]) and all(r['passed'] for r in recordings if not r.get('infrastructure_invalid')),recording_scope='Valid episodes; infrastructure-invalid attempts retained separately',recordings=recordings)
    args.output.write_text(json.dumps(report,indent=2))
    print(json.dumps({k:v for k,v in report.items() if k!='recordings'},indent=2))
    if not report['recording_checks_passed']:raise SystemExit(2)

if __name__=='__main__':main()
