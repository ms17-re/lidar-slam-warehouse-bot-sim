"""Offline evidence audit, including failed goals; never used to steer the robot."""
import argparse
import collections
import json
from pathlib import Path
import numpy as np
from scipy import ndimage
from warehouse_exploration.frontiers import Grid,candidates

def last_observed_grid(folder):
    import rosbag2_py
    import yaml
    from rclpy.serialization import deserialize_message
    from nav_msgs.msg import OccupancyGrid
    from warehouse_exploration.ros_support import grid_from_message
    reader=rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(folder/'bag'),storage_id=yaml.safe_load((folder/'bag/metadata.yaml').read_text())['rosbag2_bagfile_information']['storage_identifier']),
                rosbag2_py.ConverterOptions('',''))
    reader.set_filter(rosbag2_py.StorageFilter(topics=['/map']))
    grid=None
    while reader.has_next():
        _,data,_=reader.read_next()
        grid=grid_from_message(deserialize_message(data,OccupancyGrid))
    return grid

def audit(folder,include_bag=False):
    episode=json.loads((folder/'episode.json').read_text())
    decisions=[json.loads(s) for s in (folder/'decisions.jsonl').read_text().splitlines()]
    outcomes=[json.loads(s) for s in (folder/'outcomes.jsonl').read_text().splitlines()]
    chosen={r['decision_id']:r for r in decisions if r['selected_index'] is not None}
    resolved={r['decision_id']:r for r in outcomes}
    for row in decisions:
        items=row['candidates'];mask=row['mask'];selected=row['selected_index']
        if len(items)!=len(mask): raise ValueError('Mask length mismatch')
        if selected is not None and not (0<=selected<len(mask) and mask[selected]):
            raise ValueError('Selected infeasible candidate')
        if items and not np.isfinite([c['features'] for c in items]).all():
            raise ValueError('Nonfinite observable feature')
    if chosen.keys()!=resolved.keys():raise ValueError('Unresolved or extra decision outcome')
    failures=collections.Counter(r['outcome'] for r in outcomes)
    cancellations=collections.Counter(r.get('cancel_reason','') for r in outcomes if r['outcome']=='canceled')
    report=dict(episode=episode['id'],split=episode['split'],policy=episode['policy'],
        decisions=len(decisions),labeled_decisions=len(chosen),
        multicandidate_decisions=sum(sum(r['mask'])>1 for r in chosen.values()),
        outcomes=dict(failures),cancellations=dict(cancellations),
        nav2_error_codes=dict(collections.Counter(str(r.get('nav2_error_code')) for r in outcomes)))
    if include_bag and decisions:
        grid=last_observed_grid(folder)
        pose=decisions[-1]['robot_pose_map'];r,c=grid.index(*pose[:2])
        free=(grid.cells>=0)&(grid.cells<=25)
        clearance=ndimage.distance_transform_edt(np.pad(free,1))[1:-1,1:-1]*grid.resolution
        report['last_grid_robot_cell']=dict(row=r,col=c,value=int(grid.cells[r,c]),clearance_m=float(clearance[r,c]),matches_decision_grid=grid.fingerprint()==decisions[-1]['map_sha256'])
        # Local observed map patch is useful evidence for conservative-stop cases.
        np.savez_compressed(folder/'last_observed_grid.npz',cells=grid.cells,resolution=grid.resolution,origin=grid.origin)
    return report

def main():
    p=argparse.ArgumentParser()
    p.add_argument('campaign',type=Path);p.add_argument('--output',required=True,type=Path)
    p.add_argument('--include-bag',action='store_true')
    args=p.parse_args()
    rows=[]
    for path in sorted(args.campaign.glob('*/episode.json')):
        folder=path.parent
        if not (folder/'decisions.jsonl').exists():
            rows.append(dict(episode=folder.name,audit_error='Missing decisions'));continue
        try: rows.append(audit(folder,args.include_bag))
        except Exception as exc: rows.append(dict(episode=folder.name,audit_error=str(exc)))
    args.output.write_text(json.dumps(rows,indent=2))
    print(json.dumps(rows,indent=2))

if __name__=='__main__':main()
