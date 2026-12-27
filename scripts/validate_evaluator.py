"""Disposable live adapter checks, explicitly excluded from benchmark results."""
import argparse
import json
import math
import os
import subprocess
import time
from pathlib import Path

import rclpy
from geometry_msgs.msg import Twist
from warehouse_benchmark.mission import Runner
from warehouse_benchmark.suite import stop_group


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--phase', required=True, choices=['contact', 'timeout'])
    parser.add_argument('--output', required=True, type=Path)
    args = parser.parse_args()
    root = Path(__file__).resolve().parents[1]
    out = args.output.resolve()
    out.mkdir(parents=True, exist_ok=False)
    os.environ.update(ROS_DOMAIN_ID='89', GZ_PARTITION=f'evaluator_{args.phase}_{os.getpid()}',
                      ROS_LOG_DIR=str(out / 'ros_logs'))
    config = json.loads((root / 'src/warehouse_benchmark/config/mission.json').read_text())
    if args.phase == 'timeout':
        config['goal_timeout_s'] = 0.25
    report = dict(kind='evaluator_adapter_validation', benchmark_results=False,
                  phase=args.phase, seed=11, passed=False, config=config)
    launch = runner = None
    rclpy.init()
    try:
        with (out / 'launch.log').open('w') as stream:
            launch = subprocess.Popen(['ros2', 'launch', 'warehouse_benchmark', 'warehouse.launch.py',
                                       'mode:=' + ('mapping' if args.phase == 'contact' else 'navigation'),
                                       f'map:={root / "maps/warehouse.yaml"}', 'seed:=11',
                                       'gui:=false', 'rviz:=false', f'artifact_dir:={out / "generated"}'],
                                      stdout=stream, stderr=subprocess.STDOUT, start_new_session=True)
            runner = Runner(config, out)
            if not runner.wait(lambda: runner.now_s() > 0 and runner.latest_truth is not None and
                               time.monotonic()-runner.last_contact_wall < 1, 90):
                raise RuntimeError('Clock, ground truth or contact stream unavailable')
            # Truth is inspected only to assess reset and record outcomes, never to steer.
            report['reset_truth_map'] = runner.latest_truth
            report['reset_position_error_m'] = math.hypot(*runner.latest_truth[:2])
            if report['reset_position_error_m'] > 0.1:
                raise RuntimeError('Fresh world did not reset to the known spawn')
            if args.phase == 'timeout':
                runner.initialize()
                runner.active = True
                report['goal'] = runner.goal(config['goals'][0])
                report['passed'] = (report['goal']['outcome'] == 'timeout' and
                                    report['goal'].get('nav2_status') == 5)
            else:
                # Floor contacts must not be counted as obstacle collisions.
                runner.active = True
                start = runner.now_s()
                if not runner.wait(lambda: runner.now_s()-start >= 3, 30):
                    raise RuntimeError('Stationary contact observation timed out')
                report['stationary_collision_episodes'] = runner.collisions.count
                if runner.collisions.count:
                    raise RuntimeError('Floor support was incorrectly counted as collision')
                # Fixed open-loop turn toward the nearby bottom wall; no truth feedback.
                command = Twist()
                command.angular.z = -0.5
                start, wall_end = runner.now_s(), time.monotonic()+45
                while runner.now_s()-start < 3.4 and time.monotonic() < wall_end:
                    runner.stop.publish(command)
                    runner.pump()
                runner.stop.publish(Twist())
                start = runner.now_s()
                runner.wait(lambda: runner.now_s()-start >= 0.5, 10)
                command = Twist()
                command.linear.x = 0.1
                start, wall_end = runner.now_s(), time.monotonic()+90
                while (not runner.collisions.count and runner.now_s()-start < 15 and
                       time.monotonic() < wall_end):
                    runner.stop.publish(command)
                    runner.pump()
                runner.stop.publish(Twist())
                report['contact_collision_episodes'] = runner.collisions.count
                report['final_truth_map'] = runner.latest_truth
                report['passed'] = runner.collisions.count > 0
                if not report['passed']:
                    report['error'] = 'No collision detected before the fixed drive deadline'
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
        (out / 'validation.json').write_text(json.dumps(report, indent=2))
        print(json.dumps(report, indent=2), flush=True)
    raise SystemExit(0 if report['passed'] else 1)


if __name__ == '__main__':
    main()
