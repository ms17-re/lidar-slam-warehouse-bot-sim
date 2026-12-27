"""One mission per fresh world; truth is read exclusively for measurement."""
import argparse
import csv
import json
import math
import time
from collections import deque
from pathlib import Path

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from nav2_msgs.action import NavigateToPose
from lifecycle_msgs.srv import GetState
from ros_gz_interfaces.msg import Contacts
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformListener, TransformException
from warehouse_benchmark.metrics import (Accumulator, CollisionEpisodes, errors,
                                          world_to_map, yaw)


class Runner(Node):
    def __init__(self, config, output):
        super().__init__('warehouse_mission', parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.config, self.output = config, output
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.initial = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
        self.stop = self.create_publisher(Twist, '/cmd_vel', 10)
        self.subs = [self.create_subscription(TFMessage, '/benchmark/ground_truth', self.truth, qos_profile_sensor_data),
                     self.create_subscription(Contacts, '/benchmark/contacts', self.contacts, qos_profile_sensor_data)]
        self.queue = deque()
        self.metrics = Accumulator()
        self.collisions = CollisionEpisodes()
        self.last_truth_wall = self.last_contact_wall = 0.0
        self.latest_truth = None
        self.latest_truth_sim = -1.0
        self.previous_sample_sim = None
        self.truth_max_gap_s = 0.0
        self.last_sample = -1.0
        self.active = False
        self.telemetry = (output / 'telemetry.csv').open('w', newline='')
        self.writer = csv.writer(self.telemetry)
        self.writer.writerow(['sim_s', 'truth_x', 'truth_y', 'truth_yaw', 'estimate_x', 'estimate_y', 'estimate_yaw'])

    def now_s(self):
        return self.get_clock().now().nanoseconds / 1e9

    def estimate(self, stamp=None):
        t = self.buffer.lookup_transform('map', 'base_footprint', stamp or Time())
        return t.transform.translation.x, t.transform.translation.y, yaw(t.transform.rotation)

    def truth(self, msg):
        for t in msg.transforms:
            if t.child_frame_id.strip('/') != 'turtlebot3_waffle':
                continue
            stamp = Time.from_msg(t.header.stamp)
            sec = stamp.nanoseconds / 1e9
            truth = world_to_map(t.transform.translation.x, t.transform.translation.y,
                                 yaw(t.transform.rotation), self.config['map_origin_world'])
            self.latest_truth = truth
            self.latest_truth_sim = sec
            self.last_truth_wall = time.monotonic()
            if self.active and sec-self.last_sample >= 0.099:
                self.last_sample = sec
                self.queue.append((stamp, truth))

    def contacts(self, msg):
        self.last_contact_wall = time.monotonic()
        if not self.active:
            return
        # Robot sensors provide contacts; require fully scoped names before filtering floor.
        hit = False
        for c in msg.contacts:
            names = (c.collision1.name, c.collision2.name)
            if not all(names):
                raise RuntimeError('Contact bridge omitted collision names')
            if any('ground_plane::' in n for n in names):
                continue
            hit = True
        self.collisions.update(self.now_s(), hit)

    def pump(self):
        rclpy.spin_once(self, timeout_sec=0.02)
        # Wait for TF to catch up; query at the truth stamp, never latest TF for RMSE.
        while self.queue and self.now_s()-self.queue[0][0].nanoseconds/1e9 > 0.2:
            stamp, truth = self.queue.popleft()
            sec = stamp.nanoseconds/1e9
            if self.previous_sample_sim is not None:
                self.truth_max_gap_s = max(self.truth_max_gap_s, sec-self.previous_sample_sim)
            self.previous_sample_sim = sec
            estimate = None
            try:
                estimate = self.estimate(stamp)
            except TransformException:
                pass
            self.metrics.add(truth, estimate)
            self.writer.writerow([stamp.nanoseconds/1e9, *truth, *(estimate or ('', '', ''))])

    def wait(self, predicate, wall_limit):
        deadline = time.monotonic()+wall_limit
        while rclpy.ok() and time.monotonic() < deadline:
            self.pump()
            if predicate():
                return True
        return False

    def wait_active(self, name):
        # Localization must receive its prior before navigation costmaps can activate.
        client = self.create_client(GetState, f'/{name}/get_state')
        deadline = time.monotonic()+60
        active = False
        while time.monotonic() < deadline:
            if not self.wait(client.service_is_ready, min(5, max(0, deadline-time.monotonic()))):
                continue
            state = client.call_async(GetState.Request())
            if self.wait(state.done, min(5, max(0, deadline-time.monotonic()))):
                if state.result().current_state.id == 3:
                    active = True
                    break
            # Spin between state queries; do not flood the lifecycle service.
            until = time.monotonic()+0.2
            self.wait(lambda: time.monotonic() >= until, 0.3)
        self.destroy_client(client)
        if not active:
            raise RuntimeError(f'{name} lifecycle did not become active')

    def initialize(self):
        if not self.wait(lambda: self.now_s() > 0, 90):
            raise RuntimeError('Clock unavailable after 90 wall seconds')
        self.wait_active('amcl')
        if not self.wait(lambda: self.initial.get_subscription_count() > 0, 30):
            raise RuntimeError('AMCL initial-pose subscription unavailable')
        pose = PoseWithCovarianceStamped()
        pose.header.frame_id = 'map'
        x, y, a = self.config['initial_pose_map']
        pose.pose.pose.position.x, pose.pose.pose.position.y = x, y
        pose.pose.pose.orientation.z, pose.pose.pose.orientation.w = math.sin(a/2), math.cos(a/2)
        pose.pose.covariance[0] = pose.pose.covariance[7] = 0.04
        pose.pose.covariance[35] = 0.04
        # Fixed documented prior, independent of runtime ground truth.
        for _ in range(5):
            pose.header.stamp = self.get_clock().now().to_msg()
            self.initial.publish(pose)
            end = time.monotonic()+0.3
            self.wait(lambda: time.monotonic() >= end, 0.5)

        def ready():
            try:
                self.estimate()
                return (time.monotonic()-self.last_truth_wall < 1 and
                        time.monotonic()-self.last_contact_wall < 1)
            except TransformException:
                return False
        if not self.wait(ready, 60):
            raise RuntimeError('Missing map TF, ground truth or contact heartbeat; trial invalid')
        self.wait_active('bt_navigator')
        if not self.wait(self.client.server_is_ready, 30):
            raise RuntimeError('NavigateToPose unavailable after localization')

    def goal(self, item):
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        x, y, a = item['pose']
        goal.pose.pose.position.x, goal.pose.pose.position.y = float(x), float(y)
        goal.pose.pose.orientation.z, goal.pose.pose.orientation.w = math.sin(a/2), math.cos(a/2)
        sent = self.client.send_goal_async(goal)
        if not self.wait(sent.done, 10):
            raise RuntimeError('Goal acknowledgement timed out; destroy trial')
        handle = sent.result()
        if not handle.accepted:
            return dict(name=item['name'], outcome='rejected', elapsed_s=0.0)
        result = handle.get_result_async()
        start, wall_start = self.now_s(), time.monotonic()
        last_clock, last_progress = start, wall_start
        outcome = None
        while rclpy.ok():
            self.pump()
            now, wall = self.now_s(), time.monotonic()
            if now < last_clock:
                raise RuntimeError('Clock moved backwards inside trial')
            if now > last_clock:
                last_progress = wall
            last_clock = now
            if wall-last_progress > 10 or wall-wall_start > 600:
                raise RuntimeError('Clock stalled or wall watchdog exceeded')
            if (wall-self.last_truth_wall > 2 or wall-self.last_contact_wall > 2 or
                    now-self.latest_truth_sim > 0.5):
                raise RuntimeError('Evaluation telemetry lost')
            if self.collisions.count:
                outcome = 'collision'
                break
            if now-start >= self.config['goal_timeout_s']:
                outcome = 'timeout'
                break
            if result.done():
                outcome = 'succeeded' if result.result().status == 4 else 'nav2_failed'
                break
        if outcome != 'succeeded' and not result.done():
            cancel = handle.cancel_goal_async()
            if not self.wait(cancel.done, 5) or not self.wait(result.done, 5):
                raise RuntimeError('Cancellation unconfirmed; destroy trial')
        record = dict(name=item['name'], outcome=outcome, elapsed_s=self.now_s()-start)
        if result.done():
            terminal = result.result()
            record.update(nav2_status=terminal.status,
                          nav2_error_code=getattr(terminal.result, 'error_code', None),
                          nav2_error_message=getattr(terminal.result, 'error_msg', None))
        if self.latest_truth is not None:
            p, h = errors(self.latest_truth, item['pose'])
            record.update(truth_goal_position_error_m=p, truth_goal_heading_error_rad=abs(h))
        if outcome == 'succeeded':
            try:
                p, h = errors(self.estimate(), item['pose'])
                record.update(estimated_goal_position_error_m=p, estimated_goal_heading_error_rad=abs(h))
                if p > self.config['position_tolerance_m'] or abs(h) > self.config['heading_tolerance_rad']:
                    record['outcome'] = 'goal_tolerance_failed'
            except TransformException:
                record['outcome'] = 'missing_endpoint_tf'
        return record


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--mission', required=True, type=Path)
    parser.add_argument('--output', required=True, type=Path)
    args = parser.parse_args()
    config = json.loads(args.mission.read_text())
    args.output.mkdir(parents=True, exist_ok=True)
    rclpy.init()
    runner = Runner(config, args.output)
    report = dict(schema_version=1, mission=config, goals=[], valid=False, success=False)
    start = None
    try:
        runner.initialize()
        start = runner.now_s()
        runner.active = True
        for goal in config['goals']:
            record = runner.goal(goal)
            report['goals'].append(record)
            if record['outcome'] != 'succeeded':
                break
        report['travel_time_s'] = runner.now_s()-start
        # Flush delayed synchronized samples after zeroing the command.
        runner.active = False
        runner.stop.publish(Twist())
        end = time.monotonic()+0.5
        runner.wait(lambda: time.monotonic() >= end, 1)
        report.update(runner.metrics.result())
        report['collision_count'] = runner.collisions.count
        report['truth_max_gap_s'] = runner.truth_max_gap_s
        report['valid'] = runner.truth_max_gap_s <= 0.5
        report['path_valid'] = report['truth_samples'] >= 2
        if not report['path_valid']:
            report['path_length_m'] = None
        report['localization_valid'] = (report['matched_samples'] >= 10 and
                                         report['localization_coverage'] >= 0.95)
        report['success'] = (len(report['goals']) == len(config['goals']) and
                             all(g['outcome'] == 'succeeded' for g in report['goals']) and
                             report['collision_count'] == 0)
    except (Exception, KeyboardInterrupt) as exc:
        report['error'] = str(exc) or type(exc).__name__
        if start is not None:
            report['travel_time_s'] = runner.now_s()-start
        report.update(runner.metrics.result())
        report['collision_count'] = runner.collisions.count
    finally:
        if rclpy.ok():
            runner.stop.publish(Twist())
        runner.telemetry.close()
        (args.output / 'result.json').write_text(json.dumps(report, indent=2, allow_nan=False))
        runner.destroy_node()
        rclpy.try_shutdown()
    raise SystemExit(0 if report['valid'] else 2)
