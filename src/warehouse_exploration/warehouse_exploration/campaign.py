"""Serial fresh-process episodes; explicit held-out layout partitions and provenance."""
import argparse
import hashlib
import json
import os
import platform
import subprocess
import time
from pathlib import Path
from ament_index_python.packages import get_package_share_directory as share
from warehouse_benchmark.suite import stop_group
from warehouse_exploration.layouts import verify_splits

def digest(path): return hashlib.sha256(Path(path).read_bytes()).hexdigest()

def main():
    own=Path(share('warehouse_exploration'))
    p=argparse.ArgumentParser()
    p.add_argument('--phase',required=True,choices=('development','train','validation','test'))
    p.add_argument('--policies',nargs='+',choices=('nearest','teacher','learned'),default=['teacher'])
    p.add_argument('--output',required=True,type=Path)
    p.add_argument('--model',type=Path)
    p.add_argument('--config',type=Path,default=own/'config/exploration.json')
    p.add_argument('--splits',type=Path,default=own/'config/splits.json')
    p.add_argument('--max-episodes',type=int)
    args=p.parse_args()
    if platform.system()!='Linux' or os.environ.get('ROS_DISTRO')!='jazzy':
        p.error('Use the Ubuntu 24.04/Jazzy environment')
    split_config=json.loads(args.splits.read_text()); verify_splits(split_config)
    if args.phase in ('train','validation') and args.policies!=['teacher']:
        p.error('Demonstration partitions require the teacher policy')
    if 'learned' in args.policies and (args.model is None or not args.model.is_file()):
        p.error('A trained exported policy.json is required')
    out=args.output.resolve(); out.mkdir(parents=True,exist_ok=False)
    (out/'config.json').write_bytes(args.config.read_bytes())
    (out/'splits.json').write_bytes(args.splits.read_bytes())
    versions=subprocess.check_output(['dpkg-query','-W','-f=${Package}\t${Version}\n'],text=True)
    (out/'packages.lock.tsv').write_text(versions)
    hashes={}
    for package in ('warehouse_benchmark','warehouse_exploration'):
        root=Path(share(package))
        for path in root.rglob('*'):
            if path.is_file() and path.suffix in ('.py','.json','.yaml','.xml','.xacro','.urdf'):
                hashes[package+'/'+str(path.relative_to(root))]=digest(path)
    import warehouse_exploration,warehouse_benchmark
    for package in (warehouse_exploration,warehouse_benchmark):
        for path in Path(package.__file__).parent.glob('*.py'):
            hashes[package.__name__+'/implementation/'+path.name]=digest(path)
    if args.model:
        copied=out/'policy.json'; copied.write_bytes(args.model.read_bytes()); model=copied
    else: model=None
    manifest=dict(phase=args.phase,policies=args.policies,platform=platform.platform(),
        python=platform.python_version(),config_sha256=digest(args.config),
        splits_sha256=digest(args.splits),inputs_sha256=hashes,
        model_sha256=digest(model) if model else None,
        gazebo_version=subprocess.check_output(['gz','sim','--versions'],text=True),
        rendering='LIBGL_ALWAYS_SOFTWARE=1',seeding='Gazebo seed; ROS/physics scheduling not bitwise controlled')
    (out/'manifest.json').write_text(json.dumps(manifest,indent=2))
    selected=split_config[args.phase]
    episodes=[(family,layout_seed,simulation_seed,policy)
        for family in selected['families'] for layout_seed in selected['layout_seeds']
        for simulation_seed in selected['simulation_seeds'] for policy in args.policies]
    if args.max_episodes: episodes=episodes[:args.max_episodes]
    (out/'expected_episodes.json').write_text(json.dumps(episodes,indent=2))
    results=[]
    for index,(family,layout_seed,simulation_seed,policy) in enumerate(episodes):
        identifier=f'{family}_layout{layout_seed}_sim{simulation_seed}_{policy}'
        episode=out/identifier; episode.mkdir()
        domain=50+index%40
        spec=dict(id=identifier,split=args.phase,family=family,layout_seed=layout_seed,
                  simulation_seed=simulation_seed,policy=policy,ros_domain_id=domain)
        (episode/'episode.json').write_text(json.dumps(spec,indent=2))
        env=dict(os.environ,ROS_DOMAIN_ID=str(domain),GZ_PARTITION=f'explore_{out.name}_{identifier}',
                 ROS_LOG_DIR=str(episode/'ros_logs'),LIBGL_ALWAYS_SOFTWARE='1')
        process=None; error=None
        try:
            with (episode/'launch.log').open('w') as stream:
                process=subprocess.Popen(['ros2','launch','warehouse_exploration','exploration.launch.py',
                    f'family:={family}',f'layout_seed:={layout_seed}',f'seed:={simulation_seed}',
                    f'policy:={policy}',*([f'model:={model}'] if model else []),
                    f'config:={out/"config.json"}',f'artifact_dir:={episode}',
                    'gui:=false','rviz:=false','record:=true'],
                    env=env,stdout=stream,stderr=subprocess.STDOUT,start_new_session=True)
                process.wait(timeout=1800)
        except (Exception,KeyboardInterrupt) as exc:
            error=str(exc) or type(exc).__name__
        finally: stop_group(process)
        result_path=episode/'evaluation.json'
        if result_path.exists():
            result=json.loads(result_path.read_text())
            if error: result.update(valid=False,error=error)
        else: result=dict(valid=False,error=error or 'Missing evaluation result',final_coverage=None)
        result.update(episode_id=identifier,split=args.phase,family=family,
                      layout_seed=layout_seed,simulation_seed=simulation_seed,policy=policy)
        (episode/'result.json').write_text(json.dumps(result,indent=2,allow_nan=False))
        results.append(result)
        print(f'{identifier}: valid={result["valid"]}, coverage={result.get("final_coverage")}, stop={result.get("stop_reason")}',flush=True)
        if error=='KeyboardInterrupt': break
    (out/'campaign_results.json').write_text(json.dumps(results,indent=2,allow_nan=False))

if __name__=='__main__': main()
