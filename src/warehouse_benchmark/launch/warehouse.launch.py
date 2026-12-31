"""Jazzy/Harmonic only. Use upstream bringup, robot geometry and Nav2 defaults."""
import json
import os
import tempfile
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument,
                            ExecuteProcess, IncludeLaunchDescription, OpaqueFunction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from warehouse_benchmark.assets import make_world, instrument_robot


def include(package, filename, **args):
    return IncludeLaunchDescription(PythonLaunchDescriptionSource(
        str(Path(share(package)) / 'launch' / filename)), launch_arguments=args.items())


def build(context):
    get = lambda key: LaunchConfiguration(key).perform(context)
    mode = get('mode')
    if mode not in ('mapping', 'navigation'):
        raise ValueError('mode must be mapping or navigation')
    map_path = Path(get('map')).expanduser().resolve()
    if mode == 'navigation' and not map_path.is_file():
        raise ValueError('Navigation requires an existing saved map YAML')
    out = Path(get('artifact_dir')).expanduser().resolve()
    out.mkdir(parents=True, exist_ok=True)
    own, sim, nav = map(Path, (share('warehouse_benchmark'), share('nav2_minimal_tb3_sim'), share('nav2_bringup')))
    seed, noise, count = int(get('seed')), float(get('lidar_stddev')), int(get('obstacles'))
    friction = None if get('wheel_friction') == 'nominal' else float(get('wheel_friction'))
    if mode == 'mapping' and (noise != 0.01 or count != 0 or friction is not None):
        raise ValueError('Create the reference map only in nominal conditions')
    layout_path = Path(get('layout')).expanduser().resolve() if get('layout') else own / 'worlds/layout.json'
    positions = make_world(layout_path, out / 'warehouse.sdf', count, seed)
    instrument_robot(sim / 'urdf/gz_waffle.sdf.xacro', out / 'robot.sdf', noise, friction)
    params = yaml.safe_load((nav / 'params/nav2_params.yaml').read_text())

    def patch(tree):
        if isinstance(tree, dict):
            if 'ros__parameters' in tree:
                tree['ros__parameters']['use_sim_time'] = True
                # Jazzy supports Twist; explicitly select it across command publishers.
                tree['ros__parameters']['enable_stamped_cmd_vel'] = False
            for value in tree.values():
                patch(value)
    patch(params)
    params['amcl']['ros__parameters']['set_initial_pose'] = False
    # Upstream's 20 ms BT action acknowledgement deadline was exceeded during
    # recorded CPU-rendered trials on this laptop. This is not the mission timeout.
    params['bt_navigator']['ros__parameters']['default_server_timeout'] = 1000
    params['bt_navigator']['ros__parameters']['default_cancel_timeout'] = 1000
    params['controller_server']['ros__parameters']['FollowPath']['visualize'] = False
    # Leave stopping margin inside the unchanged 0.25 m / 0.25 rad benchmark limits.
    goal_checker = params['controller_server']['ros__parameters']['general_goal_checker']
    goal_checker['xy_goal_tolerance'] = 0.20
    goal_checker['yaw_goal_tolerance'] = 0.20
    (out / 'nav2.yaml').write_text(yaml.safe_dump(params))
    bridge = []
    for topic, ros, gz in [('/clock', 'rosgraph_msgs/msg/Clock', 'Clock'),
                           ('/scan', 'sensor_msgs/msg/LaserScan', 'LaserScan'),
                           ('/odom', 'nav_msgs/msg/Odometry', 'Odometry'),
                           ('/tf', 'tf2_msgs/msg/TFMessage', 'Pose_V'),
                           ('/joint_states', 'sensor_msgs/msg/JointState', 'Model'),
                           ('/benchmark/contacts', 'ros_gz_interfaces/msg/Contacts', 'Contacts')]:
        bridge.append(dict(topic_name=topic, ros_type_name=ros,
                           gz_type_name='gz.msgs.' + gz, direction='GZ_TO_ROS'))
    bridge.append(dict(ros_topic_name='/benchmark/ground_truth',
                       gz_topic_name='/model/turtlebot3_waffle/pose',
                       ros_type_name='tf2_msgs/msg/TFMessage', gz_type_name='gz.msgs.Pose_V',
                       direction='GZ_TO_ROS'))
    bridge.append(dict(topic_name='/cmd_vel', ros_type_name='geometry_msgs/msg/Twist',
                       gz_type_name='gz.msgs.Twist', direction='ROS_TO_GZ'))
    (out / 'bridge.yaml').write_text(yaml.safe_dump(bridge))
    (out / 'launch_config.json').write_text(json.dumps(dict(
        mode=mode, seed=seed, lidar_stddev=noise, obstacles=count, wheel_friction=friction,
        obstacle_positions=positions, spawn_world=[-4, -3, 0], map=str(map_path)), indent=2))
    actions = [
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', str(sim.parent)),
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', str(sim / 'models')),
        ExecuteProcess(cmd=['gz', 'sim', '-r', '--seed', str(seed),
                            *(['-s'] if get('gui').lower() != 'true' else []),
                            str(out / 'warehouse.sdf')], output='screen'),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[dict(use_sim_time=True, robot_description=(sim / 'urdf/turtlebot3_waffle.urdf').read_text())]),
        Node(package='ros_gz_bridge', executable='parameter_bridge',
             parameters=[dict(use_sim_time=True, config_file=str(out / 'bridge.yaml'))]),
        Node(package='ros_gz_sim', executable='create', arguments=[
            '-world', 'warehouse', '-name', 'turtlebot3_waffle', '-file', str(out / 'robot.sdf'),
            '-x', '-4', '-y', '-3', '-z', '0.01'], output='screen'),
    ]
    if mode == 'mapping':
        actions.append(include('slam_toolbox', 'online_async_launch.py',
                               slam_params_file=str(own / 'config/slam.yaml'), use_sim_time='true'))
    else:
        actions.append(include('nav2_bringup', 'bringup_launch.py',
                               slam='False', map=str(map_path), use_sim_time='true',
                               params_file=str(out / 'nav2.yaml'), use_composition='False', autostart='true'))
    if get('rviz').lower() == 'true':
        rviz_config = own / 'config/mapping.rviz' if mode == 'mapping' else nav / 'rviz/nav2_default_view.rviz'
        actions.append(Node(package='rviz2', executable='rviz2',
                            arguments=['-d', str(rviz_config)],
                            parameters=[dict(use_sim_time=True)]))
    return actions


def generate_launch_description():
    defaults = dict(mode='mapping', map='', layout='', seed='11', lidar_stddev='0.01', obstacles='0', wheel_friction='nominal',
                    gui='true', rviz='true', artifact_dir=tempfile.mkdtemp(prefix='warehouse_'))
    return LaunchDescription([*[DeclareLaunchArgument(k, default_value=v) for k, v in defaults.items()],
                              OpaqueFunction(function=build)])
