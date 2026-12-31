"""Export compact measured evidence; raw bags and training environment stay ignored."""
import argparse
import hashlib
import json
import shutil
from pathlib import Path

def copy_file(source,destination):
    if source.is_file():
        destination.parent.mkdir(parents=True,exist_ok=True)
        shutil.copy2(source,destination)

def main():
    p=argparse.ArgumentParser()
    p.add_argument('study',type=Path)
    p.add_argument('--output',required=True,type=Path)
    p.add_argument('--navigation-gate',required=True,type=Path)
    args=p.parse_args()
    study=args.study.resolve();out=args.output.resolve()
    out.mkdir(parents=True,exist_ok=False)
    for source in (study/'analysis').iterdir():
        if source.is_file():copy_file(source,out/source.name)
    for source in (study/'model').iterdir():
        if source.is_file():copy_file(source,out/'model'/source.name)
    for phase in ('train','validation','test'):
        source=study/phase;target=out/phase
        for name in ('manifest.json','packages.lock.tsv','expected_episodes.json','campaign_results.json','config.json','splits.json','policy.json'):
            copy_file(source/name,target/name)
        for episode in sorted(source.glob('*/episode.json')):
            folder=episode.parent
            for name in ('episode.json','config.json','decisions.jsonl','outcomes.jsonl','exploration.json',
                         'evaluation.json','result.json','coverage.csv','evaluation_grid.npz',
                         'evaluation_error.json','observed_history.npz'):
                copy_file(folder/name,target/folder.name/name)
            for name in ('evaluation_layout.json','exploration_nav2.yaml','nav2.yaml','bridge.yaml','launch_config.json'):
                copy_file(folder/'generated'/name,target/folder.name/'generated'/name)
    copy_file(Path('artifacts/exploration_learning_venv/packages.lock.txt'),out/'model/packages.lock.txt')
    gate=[]
    for path in sorted(args.navigation_gate.glob('baseline_seed*/result.json')):
        result=json.loads(path.read_text())
        gate.append(dict(episode=path.parent.name,result=result,
                         sha256=hashlib.sha256(path.read_bytes()).hexdigest()))
    if len(gate)!=5 or not all(t['result'].get('valid') and t['result'].get('success') for t in gate):raise ValueError('Navigation gate must contain five measured valid successes')
    (out/'navigation_gate.json').write_text(json.dumps(dict(
        source=str(args.navigation_gate),scope='Nominal navigation gate only, not a fault-condition comparison',
        trials=gate),indent=2))
    development=Path((study/'development_source.txt').read_text().strip())
    copy_file(development/'campaign_results.json',out/'development_results.json')
    hashes={str(path.relative_to(out)):hashlib.sha256(path.read_bytes()).hexdigest()
            for path in sorted(out.rglob('*')) if path.is_file()}
    (out/'export_manifest.json').write_text(json.dumps(dict(
        source_study=str(study),files_sha256=hashes,
        exclusions='Raw rosbag and full launch/ROS logs remain under artifacts; compact decisions, outcomes, layouts, truth telemetry, model and versions are exported.',
        note='All trajectories and reported metrics are from recorded runs.'),indent=2))
    print(out)

if __name__=='__main__':main()
