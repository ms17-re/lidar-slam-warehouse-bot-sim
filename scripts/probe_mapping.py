"""Stationary live warehouse integration check; does not create a reference map."""
import argparse
import json
import math
import os
import signal
import subprocess
import time
from pathlib import Path

import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from ros_gz_interfaces.msg import Contacts
from sensor_msgs.msg import LaserScan
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformListener


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--output', required=True, type=Path)
    args = parser.parse_args()
    out = args.output.resolve()
    out.mkdir(parents=True, exist_ok=False)
    os.environ.update(ROS_DOMAIN_ID='88', GZ_PARTITION=f'warehouse_mapping_smoke_{os.getpid()}',
                      ROS_LOG_DIR=str(out / 'ros_logs'))
    report = dict(kind='warehouse_stationary_integration_smoke', benchmark_results=False, passed=False,
                  counts=dict(scan=0, truth=0, contacts=0, map=0), nonfloor_contacts=0,
                  rendering_environment={k: os.environ.get(k) for k in ('GALLIUM_DRIVER', 'LIBGL_ALWAYS_SOFTWARE')})
    launch = node = None
    rclpy.init()
    try:
        with (out / 'launch.log').open('w') as stream:
            launch = subprocess.Popen(['ros2', 'launch', 'warehouse_benchmark', 'warehouse.launch.py',
                                       'mode:=mapping', f'artifact_dir:={out / "generated"}'],
                                      stdout=stream, stderr=subprocess.STDOUT, start_new_session=True)
            node = Node('mapping_integration_probe', parameter_overrides=[Parameter('use_sim_time', value=True)])
            buffer = Buffer()
            listener = TransformListener(buffer, node)
            def scan(msg):
                if msg.header.frame_id == 'base_scan' and any(math.isfinite(r) for r in msg.ranges):
                    report['counts']['scan'] += 1
            def truth(msg):
                for t in msg.transforms:
                    if t.child_frame_id.strip('/') == 'turtlebot3_waffle':
                        report['counts']['truth'] += 1
                        report['truth_world_xy'] = [t.transform.translation.x, t.transform.translation.y]
            def contacts(msg):
                report['counts']['contacts'] += 1
                for c in msg.contacts:
                    names = [c.collision1.name, c.collision2.name]
                    if not all(names):
                        raise RuntimeError('Contact names missing from bridge')
                    if not any('ground_plane::' in name for name in names):
                        report['nonfloor_contacts'] += 1
            def mapped(msg):
                if any(cell >= 0 for cell in msg.data):
                    report['counts']['map'] += 1
            subscriptions = [node.create_subscription(LaserScan, '/scan', scan, qos_profile_sensor_data),
                             node.create_subscription(TFMessage, '/benchmark/ground_truth', truth, qos_profile_sensor_data),
                             node.create_subscription(Contacts, '/benchmark/contacts', contacts, qos_profile_sensor_data),
                             node.create_subscription(OccupancyGrid, '/map', mapped, 10)]
            deadline = time.monotonic()+120
            pairs = [('map', 'odom'), ('odom', 'base_footprint'), ('base_footprint', 'base_scan')]
            while time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=0.05)
                if launch.poll() is not None:
                    raise RuntimeError('Warehouse launch exited unexpectedly')
                report['frames_ready'] = all(buffer.can_transform(a, b, rclpy.time.Time()) for a, b in pairs)
                if all(report['counts'].values()) and report['frames_ready']:
                    report['passed'] = report['nonfloor_contacts'] == 0
                    break
            if not report['passed']:
                report['error'] = 'Stationary sensor/frame/contact check failed or timed out'
    except (Exception, KeyboardInterrupt) as exc:
        report['error'] = str(exc) or type(exc).__name__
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
                try:
                    os.killpg(launch.pid, 0)
                except ProcessLookupError:
                    break
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
        (out / 'probe.json').write_text(json.dumps(report, indent=2))
        print(json.dumps(report, indent=2), flush=True)
    raise SystemExit(0 if report['passed'] else 1)


if __name__ == '__main__':
    main()
