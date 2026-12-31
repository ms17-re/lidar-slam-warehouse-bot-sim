"""Reuse the working warehouse simulation, online SLAM and Nav2 navigation-only."""
import importlib.util
import json
import tempfile
from pathlib import Path
import yaml
from ament_index_python.packages import get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument,OpaqueFunction,ExecuteProcess,RegisterEventHandler,TimerAction,EmitEvent,IncludeLaunchDescription
from launch.events import Shutdown
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from warehouse_exploration.layouts import save

def build(context):
    get=lambda key:LaunchConfiguration(key).perform(context)
    own=Path(share('warehouse_exploration'))
    out=Path(get('artifact_dir')).expanduser().resolve()
    out.mkdir(parents=True,exist_ok=True)
    if (out/'generated').exists(): raise ValueError('Use a fresh episode directory')
    generated=out/'generated'; generated.mkdir()
    layout=generated/'evaluation_layout.json'
    save(get('family'),int(get('layout_seed')),layout)
    config=json.loads((own/'config/exploration.json').read_text())
    if get('config'):
        config.update(json.loads(Path(get('config')).read_text()))
    (out/'config.json').write_text(json.dumps(config,indent=2))
    # Call the same launch builder used by the established benchmark. Defaults
    # and robot instrumentation are reused, not reimplemented in a new tutorial.
    base=Path(share('warehouse_benchmark'))/'launch/warehouse.launch.py'
    spec=importlib.util.spec_from_file_location('working_warehouse_launch',base)
    module=importlib.util.module_from_spec(spec); spec.loader.exec_module(module)
    context.launch_configurations.update(mode='mapping',map='',layout=str(layout),
        lidar_stddev='0.01',obstacles='0',wheel_friction='nominal',artifact_dir=str(generated))
    actions=module.build(context)
    params=yaml.safe_load((generated/'nav2.yaml').read_text())
    params['planner_server']['ros__parameters']['GridBased']['allow_unknown']=False
    params['global_costmap']['global_costmap']['ros__parameters']['static_layer']['map_subscribe_transient_local']=True
    nav_params=generated/'exploration_nav2.yaml'
    nav_params.write_text(yaml.safe_dump(params))
    nav=Path(share('nav2_bringup'))/'launch/navigation_launch.py'
    actions.append(IncludeLaunchDescription(PythonLaunchDescriptionSource(str(nav)),
        launch_arguments=dict(use_sim_time='true',params_file=str(nav_params),
                              use_composition='False',autostart='true').items()))
    actions.append(Node(package='warehouse_exploration',executable='evaluate',
        arguments=['--layout',str(layout),'--config',str(out/'config.json'),'--output',str(out)],
        output='screen'))
    explorer=Node(package='warehouse_exploration',executable='explore',
        arguments=['--config',str(out/'config.json'),'--output',str(out),
                   '--policy',get('policy'),'--model',get('model')],output='screen')
    actions.append(explorer)
    if get('record').lower()=='true':
        actions.append(ExecuteProcess(cmd=['ros2','bag','record','--use-sim-time',
            '--include-hidden-topics','--qos-profile-overrides-path',
            str(Path(share('warehouse_benchmark'))/'config/bag_qos.yaml'),' -o'.strip(),str(out/'bag'),
            '/clock','/map','/scan','/odom','/tf','/tf_static','/cmd_vel',
            '/benchmark/ground_truth','/benchmark/contacts','/exploration/events',
            '/navigate_to_pose/_action/status'],output='log'))
    actions.append(RegisterEventHandler(OnProcessExit(target_action=explorer,
        on_exit=[TimerAction(period=2.,actions=[EmitEvent(event=Shutdown(reason='Exploration episode ended'))])])))
    return actions

def generate_launch_description():
    defaults=dict(family='aisles',layout_seed='100',seed='11',policy='teacher',model='',
        config='',gui='false',rviz='false',record='true',
        artifact_dir=tempfile.mkdtemp(prefix='warehouse_explore_'))
    return LaunchDescription([*[DeclareLaunchArgument(k,default_value=v) for k,v in defaults.items()],
                              OpaqueFunction(function=build)])
