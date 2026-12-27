"""Live integration smoke check of upstream Nav2; not warehouse benchmark data."""
import argparse
import json
import math
import os
import signal
import subprocess
import time
from pathlib import Path

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseWithCovarianceStamped
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener


def choose_goal():
    # Check the installed example map rather than assuming an arbitrary goal is free.
    import matplotlib.image as image
    maps = Path(get_package_share_directory('nav2_bringup')) / 'maps'
    config = yaml.safe_load((maps / 'tb3_sandbox.yaml').read_text())
    grid = image.imread(maps / config['image'])
    if grid.ndim != 2 or config.get('negate', 0) != 0:
        raise RuntimeError('Unsupported upstream map format for smoke goal selection')
    if grid.max() <= 1:
        grid = grid * 255
    ox, oy, angle = config['origin']
    if abs(angle) > 1e-6:
        raise RuntimeError('Rotated upstream map needs explicit goal inspection')
    resolution = config['resolution']
    def clear(x, y):
        for dx in (-0.35, -0.175, 0, 0.175, 0.35):
            for dy in (-0.35, -0.175, 0, 0.175, 0.35):
                col = int((x+dx-ox)/resolution)
                row = grid.shape[0]-1-int((y+dy-oy)/resolution)
                if not (0 <= row < grid.shape[0] and 0 <= col < grid.shape[1]) or grid[row, col] < 250:
                    return False
        return True
    initial = [-2.0, -0.5, 0.0]
    for dx, dy in ((0.75, 0), (0, 0.75), (-0.75, 0), (0, -0.75)):
        if all(clear(initial[0]+dx*i/20, initial[1]+dy*i/20) for i in range(21)):
            return initial, [initial[0]+dx, initial[1]+dy, 0.0]
    raise RuntimeError('No short clear test segment found; inspect the official map manually')


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    args.output = args.output.resolve()
    args.output.mkdir(parents=True, exist_ok=False)
    os.environ['ROS_DOMAIN_ID'] = '87'
    os.environ['GZ_PARTITION'] = 'warehouse_official_smoke_' + str(os.getpid())
    os.environ['ROS_LOG_DIR'] = str(args.output / 'ros_logs')
    report = dict(kind='upstream_integration_smoke', benchmark_results=False, passed=False,
                  rendering_environment={key: os.environ.get(key) for key in
                                         ('GALLIUM_DRIVER', 'LIBGL_ALWAYS_SOFTWARE')})
    launch = None
    node = None
    rclpy.init()
    try:
        initial, target = choose_goal()
        report.update(initial_pose=initial, requested_goal=target)
        with (args.output / 'launch.log').open('w') as stream:
            launch = subprocess.Popen(['ros2', 'launch', 'nav2_bringup', 'tb3_simulation_launch.py',
                                       'headless:=False'], stdout=stream, stderr=subprocess.STDOUT,
                                      start_new_session=True)
            node = Node('official_baseline_probe', parameter_overrides=[Parameter('use_sim_time', value=True)])
            buffer = Buffer()
            listener = TransformListener(buffer, node)
            counts = dict(scan=0, odom=0)
            def scan(msg):
                if any(math.isfinite(r) for r in msg.ranges):
                    counts['scan'] += 1
            def odom(msg):
                counts['odom'] += 1
            subscriptions = [node.create_subscription(LaserScan, '/scan', scan, qos_profile_sensor_data),
                             node.create_subscription(Odometry, '/odom', odom, qos_profile_sensor_data)]
            def wait(predicate, seconds):
                end = time.monotonic()+seconds
                while time.monotonic() < end:
                    rclpy.spin_once(node, timeout_sec=0.05)
                    if launch.poll() is not None:
                        raise RuntimeError('Official launch exited unexpectedly')
                    if predicate():
                        return
                raise TimeoutError('Smoke readiness/action deadline expired')
            action = ActionClient(node, NavigateToPose, 'navigate_to_pose')
            wait(lambda: node.get_clock().now().nanoseconds > 0, 120)
            def wait_active(name):
                client = node.create_client(GetState, '/' + name + '/get_state')
                wait(client.service_is_ready, 60)
                deadline = time.monotonic()+90
                while True:
                    future = client.call_async(GetState.Request())
                    wait(future.done, 10)
                    if future.result().current_state.id == 3:
                        break
                    if time.monotonic() >= deadline:
                        raise TimeoutError(name + ' did not activate')
                    until = time.monotonic()+0.5
                    wait(lambda: time.monotonic() >= until, 1)
            wait_active('amcl')
            publisher = node.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
            pose = PoseWithCovarianceStamped()
            pose.header.frame_id = 'map'
            pose.pose.pose.position.x, pose.pose.pose.position.y = initial[:2]
            pose.pose.pose.orientation.w = 1.0
            pose.pose.covariance[0] = pose.pose.covariance[7] = pose.pose.covariance[35] = 0.04
            wait(lambda: publisher.get_subscription_count() > 0, 30)
            pose.header.stamp = node.get_clock().now().to_msg()
            publisher.publish(pose)
            wait(lambda: counts['scan'] > 3 and counts['odom'] > 3 and
                 buffer.can_transform('map', 'base_footprint', rclpy.time.Time()), 60)
            wait_active('bt_navigator')
            wait(action.server_is_ready, 30)
            before = buffer.lookup_transform('odom', 'base_footprint', rclpy.time.Time())
            goal = NavigateToPose.Goal()
            goal.pose.header.frame_id = 'map'
            goal.pose.header.stamp = node.get_clock().now().to_msg()
            goal.pose.pose.position.x, goal.pose.pose.position.y = target[:2]
            goal.pose.pose.orientation.w = 1.0
            accepted = action.send_goal_async(goal)
            wait(accepted.done, 20)
            handle = accepted.result()
            if not handle.accepted:
                raise RuntimeError('Official example rejected goal')
            result = handle.get_result_async()
            wait(result.done, 240)
            after = buffer.lookup_transform('odom', 'base_footprint', rclpy.time.Time())
            movement = math.hypot(after.transform.translation.x-before.transform.translation.x,
                                  after.transform.translation.y-before.transform.translation.y)
            final = buffer.lookup_transform('map', 'base_footprint', rclpy.time.Time())
            endpoint_error = math.hypot(final.transform.translation.x-target[0], final.transform.translation.y-target[1])
            report.update(action_status=result.result().status, sensor_messages=counts,
                          odometry_displacement_m=movement, estimated_endpoint_error_m=endpoint_error,
                          simulation_time_s=node.get_clock().now().nanoseconds/1e9)
            report['passed'] = result.result().status == 4 and movement > 0.3 and endpoint_error <= 0.3
    except KeyboardInterrupt:
        report['error'] = 'Probe interrupted; see launch.log for the observed failure'
    except Exception as exc:
        report['error'] = str(exc)
    finally:
        if launch is not None:
            for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGKILL):
                try:
                    os.killpg(launch.pid, sig)
                    launch.wait(timeout=15)
                except ProcessLookupError:
                    break
                except subprocess.TimeoutExpired:
                    continue
                # A GUI can outlive the launch leader; continue cleanup if its group survives.
                try:
                    os.killpg(launch.pid, 0)
                except ProcessLookupError:
                    break
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
        (args.output / 'probe.json').write_text(json.dumps(report, indent=2))
        print(json.dumps(report, indent=2), flush=True)
    raise SystemExit(0 if report['passed'] else 1)


if __name__ == '__main__':
    main()
