"""Offline bag-to-grid replay assets; evaluation use only."""
import json
from pathlib import Path
import numpy as np

def extract_history(folder):
    target=folder/'observed_history.npz'
    if target.exists():return
    if not (folder/'bag/metadata.yaml').exists():return
    import yaml
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from nav_msgs.msg import OccupancyGrid
    from warehouse_exploration.ros_support import grid_from_message
    from warehouse_exploration.coverage import Coverage
    config=json.loads((folder/'config.json').read_text())
    layout=json.loads((folder/'generated/evaluation_layout.json').read_text())
    meter=Coverage(layout,config['coverage_resolution_m'],config['evaluation_robot_radius_m'])
    first=json.loads((folder/'decisions.jsonl').read_text().splitlines()[0])
    start=first['sim_s']-first['elapsed_s']
    metadata=yaml.safe_load((folder/'bag/metadata.yaml').read_text())['rosbag2_bagfile_information']
    reader=rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(folder/'bag'),storage_id=metadata['storage_identifier']),
                rosbag2_py.ConverterOptions('',''))
    reader.set_filter(rosbag2_py.StorageFilter(topics=['/map']))
    times=[]; masks=[]
    while reader.has_next():
        _,data,stamp=reader.read_next()
        elapsed=stamp/1e9-start
        if elapsed>config['budget_s']:break
        message=deserialize_message(data,OccupancyGrid)
        meter.update(grid_from_message(message),config['map_origin_world'])
        times.append(max(0.,elapsed));masks.append(meter.observed.copy())
    if masks:
        np.savez_compressed(target,times=np.asarray(times),observed=np.asarray(masks),
                            time_source='rosbag receive simulation timestamp',
                            note='Evaluation reachable-grid observations; truth is used for visualization only.')

def image_for(grid,observed,color):
    from matplotlib.colors import to_rgb
    image=np.full((*grid['occupied'].shape,3),.82)
    image[grid['occupied']]=.22
    image[grid['unreachable']]=[.79,.69,.81]
    image[observed]=np.asarray(to_rgb(color))*.18+.82
    return image

def plot_final_maps(groups,out):
    import matplotlib.pyplot as plt
    from warehouse_exploration.analysis import POLICIES,COLORS
    if not groups:return
    selected=[];seen=set()
    for key,group in groups:
        if (key[0],key[1]) in seen:continue
        seen.add((key[0],key[1]));selected.append((key,group))
        if len(selected)==3:break
    fig,axes=plt.subplots(len(selected),3,figsize=(9,3*len(selected)),squeeze=False)
    for row,(key,group) in enumerate(selected):
        for col,policy in enumerate(POLICIES):
            _,folder,result=next(g for g in group if g[0]==policy)
            grid=np.load(folder/'evaluation_grid.npz')
            history=folder/'observed_history.npz'
            observed=np.load(history)['observed'][-1] if history.exists() else grid['observed']
            b=grid['bounds']
            axes[row,col].imshow(image_for(grid,observed,COLORS[policy]),origin='lower',extent=[b[0],b[2],b[1],b[3]])
            axes[row,col].set_title(f"{policy}: {result['final_coverage']:.1%}",fontsize=9)
            axes[row,col].set_xlabel(f'layout {key[1]}, simulation seed {key[2]}',fontsize=8)
            axes[row,col].set_xticks([]);axes[row,col].set_yticks([])
    fig.suptitle('Recorded observed reachable area (tinted), unseen area (gray), sealed free space (purple)',fontsize=10)
    fig.tight_layout(rect=(0,0,1,.96));fig.savefig(out/'observed_maps.png',dpi=160)
    plt.close(fig)
