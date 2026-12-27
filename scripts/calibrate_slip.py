"""Fixed open-loop traction probe; diagnostic data, not delivery results."""
import argparse
import csv
import hashlib
import json
import os
import subprocess
import time
from pathlib import Path

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from warehouse_benchmark.metrics import yaw
from warehouse_benchmark.mission import Runner
from warehouse_benchmark.suite import stop_group


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--output', required=True, type=Path)
    p.add_argument('--friction', default='nominal')
    p.add_argument('--seed', default=11, type=int)
    args = p.parse_args()
    root = Path(__file__).resolve().parents[1]
    out = args.output.resolve()
    out.mkdir(parents=True, exist_ok=False)
    os.environ.update(ROS_DOMAIN_ID='90', GZ_PARTITION=f'slip_probe_{os.getpid()}',
                      ROS_LOG_DIR=str(out / 'ros_logs'))
    config = json.loads((root / 'src/warehouse_benchmark/config/mission.json').read_text())
    # Repeated acceleration pulses provoke traction loss without steering from truth.
    schedule = [(0.35, 0., 1.), (0., 0., 1.)] * 4 + [(0., 0.8, 2.), (0., 0., 2.)]
    report = dict(kind='traction_calibration', benchmark_results=False, seed=args.seed,
                  wheel_friction=args.friction, schedule=schedule, valid=False,
                  script_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest())
    launch = runner = None
    truth, odom = [], []
    rclpy.init()
    try:
        with (out / 'launch.log').open('w') as log:
            launch = subprocess.Popen(['ros2', 'launch', 'warehouse_benchmark', 'warehouse.launch.py',
                'mode:=navigation', f'map:={root / "maps/warehouse.yaml"}', f'seed:={args.seed}',
                f'wheel_friction:={args.friction}', 'gui:=false', 'rviz:=false',
                f'artifact_dir:={out / "generated"}'], stdout=log, stderr=subprocess.STDOUT,
                start_new_session=True)
            runner = Runner(config, out)
            def on_odom(msg):
                t = msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9
                pos = msg.pose.pose
                odom.append((t, pos.position.x, pos.position.y, yaw(pos.orientation)))
            sub = runner.create_subscription(Odometry, '/odom', on_odom, qos_profile_sensor_data)
            if not runner.wait(lambda: runner.latest_truth is not None and len(odom) > 20 and
                               time.monotonic()-runner.last_contact_wall < 1, 90):
                raise RuntimeError('Probe telemetry unavailable')
            if np.hypot(*runner.latest_truth[:2]) > .1:
                raise RuntimeError('Fresh spawn outside reset tolerance')
            runner.active = True
            start = runner.now_s()
            for linear, angular, duration in schedule:
                command = Twist()
                command.linear.x, command.angular.z = linear, angular
                end, deadline = runner.now_s()+duration, time.monotonic()+45
                while runner.now_s() < end:
                    if time.monotonic() > deadline or launch.poll() is not None:
                        raise RuntimeError('Probe simulation stalled')
                    if time.monotonic()-runner.last_truth_wall > 2 or runner.collisions.count:
                        raise RuntimeError('Stale truth or obstacle contact during probe')
                    runner.stop.publish(command)
                    runner.pump()
                    t = runner.latest_truth_sim
                    if not truth or t > truth[-1][0]:
                        truth.append((t, *runner.latest_truth))
            a, b = np.asarray(truth), np.asarray(odom)
            a = a[(a[:, 0] >= max(start, b[0, 0])) & (a[:, 0] <= b[-1, 0])]
            if len(a) < 100 or np.max(np.diff(a[:, 0])) > .5 or np.max(np.diff(b[:, 0])) > .5:
                raise RuntimeError('Insufficient synchronized probe samples')
            interp = np.column_stack([np.interp(a[:, 0], b[:, 0],
                np.unwrap(b[:, i]) if i == 3 else b[:, i]) for i in (1, 2, 3)])
            aligned = np.column_stack([a, interp])
            with (out / 'probe.csv').open('w', newline='') as f:
                writer = csv.writer(f)
                writer.writerow(['sim_s', 'truth_x', 'truth_y', 'truth_yaw', 'odom_x', 'odom_y', 'odom_yaw'])
                writer.writerows(aligned)
            # Start-relative displacement avoids conflating odom's origin with spawn.
            delta = (interp[-1, :2]-interp[0, :2]) - (a[-1, 1:3]-a[0, 1:3])
            true_turn = np.unwrap(a[:, 3])[-1]-np.unwrap(a[:, 3])[0]
            odo_turn = interp[-1, 2]-interp[0, 2]
            report.update(valid=True, samples=len(a), collision_count=runner.collisions.count,
                truth_path_m=float(np.linalg.norm(np.diff(a[:, 1:3], axis=0), axis=1).sum()),
                odom_path_m=float(np.linalg.norm(np.diff(interp[:, :2], axis=0), axis=1).sum()),
                displacement_disagreement_m=float(np.linalg.norm(delta)),
                truth_heading_change_rad=float(true_turn), odom_heading_change_rad=float(odo_turn),
                heading_disagreement_rad=float(odo_turn-true_turn))
    except (Exception, KeyboardInterrupt) as exc:
        report['error'] = str(exc) or type(exc).__name__
    finally:
        if runner is not None:
            if rclpy.ok():
                runner.stop.publish(Twist())
            runner.telemetry.close()
            runner.destroy_node()
        rclpy.try_shutdown()
        stop_group(launch)
        (out / 'calibration.json').write_text(json.dumps(report, indent=2))
        print(json.dumps(report, indent=2), flush=True)
    raise SystemExit(0 if report['valid'] else 1)


if __name__ == '__main__':
    main()
