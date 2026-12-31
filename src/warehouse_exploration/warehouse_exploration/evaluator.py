"""Separate evaluator: privileged truth geometry never enters the exploration node."""
import argparse
import csv
import json
import math
import time
from pathlib import Path
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import OccupancyGrid
from ros_gz_interfaces.msg import Contacts
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage
from warehouse_benchmark.metrics import CollisionEpisodes,world_to_map
from warehouse_exploration.coverage import Coverage
from warehouse_exploration.ros_support import MAP_QOS,EVENT_QOS,grid_from_message,yaw,nonfloor_contact

class Evaluator(Node):
    def __init__(self,layout,config,out):
        super().__init__('exploration_evaluator',parameter_overrides=[Parameter('use_sim_time',value=True)])
        self.config,self.out=config,out
        self.coverage=Coverage(layout,config['coverage_resolution_m'],config['evaluation_robot_radius_m'])
        self.grid=None; self.truth=None; self.start=None; self.done=False; self.end_result=None
        self.truth_stamp=None; self.last_truth_wall=0.; self.last_contact_wall=0.
        self.max_truth_gap=0.; self.last_path_stamp=None; self.path=0.; self.previous_xy=None
        self.threshold_time=None; self.threshold_path=None; self.final_coverage=None
        self.collisions=CollisionEpisodes(); self.latencies=[]; self.visited=set(); self.repeated=0
        self.alignment_valid=None; self.samples=0
        self.csv=(out/'coverage.csv').open('w',newline='')
        self.writer=csv.writer(self.csv)
        self.writer.writerow(['elapsed_s','coverage','path_m','truth_x','truth_y','truth_yaw'])
        self.subs=[
            self.create_subscription(OccupancyGrid,'/map',self.on_map,MAP_QOS),
            self.create_subscription(TFMessage,'/benchmark/ground_truth',self.on_truth,qos_profile_sensor_data),
            self.create_subscription(Contacts,'/benchmark/contacts',self.on_contact,qos_profile_sensor_data),
            self.create_subscription(String,'/exploration/events',self.on_event,EVENT_QOS)]
        self.timer=self.create_timer(1.,self.sample)

    def now(self): return self.get_clock().now().nanoseconds/1e9
    def on_map(self,msg): self.grid=grid_from_message(msg)
    def on_truth(self,msg):
        for t in msg.transforms:
            if t.child_frame_id.strip('/')!='turtlebot3_waffle': continue
            stamp=t.header.stamp.sec+t.header.stamp.nanosec/1e9
            pose=world_to_map(t.transform.translation.x,t.transform.translation.y,
                              yaw(t.transform.rotation),self.config['map_origin_world'])
            if self.start is not None and self.truth_stamp is not None:
                self.max_truth_gap=max(self.max_truth_gap,stamp-self.truth_stamp)
            self.truth_stamp=stamp; self.truth=pose; self.last_truth_wall=time.monotonic()
            if self.start is None or stamp<self.start or self.done: return
            if self.last_path_stamp is None or stamp-self.last_path_stamp>=.099:
                if self.previous_xy is not None:
                    self.path+=math.hypot(pose[0]-self.previous_xy[0],pose[1]-self.previous_xy[1])
                self.previous_xy=pose[:2]; self.last_path_stamp=stamp
                cell=(math.floor(pose[0]/.5),math.floor(pose[1]/.5))
                if not hasattr(self,'previous_cell') or cell!=self.previous_cell:
                    if cell in self.visited: self.repeated+=1
                    self.visited.add(cell); self.previous_cell=cell

    def on_contact(self,msg):
        self.last_contact_wall=time.monotonic()
        if self.start is not None and not self.done:
            self.collisions.update(self.now(),nonfloor_contact(msg))

    def on_event(self,msg):
        event=json.loads(msg.data)
        if event['kind']=='episode_start':
            self.start=float(event['sim_s'])
            estimate=event['robot_pose_map']
            self.alignment_valid=(self.truth is not None and
                math.hypot(estimate[0]-self.truth[0],estimate[1]-self.truth[1])<=.15 and
                abs(math.atan2(math.sin(estimate[2]-self.truth[2]),math.cos(estimate[2]-self.truth[2])))<=.15)
            self.sample()
        elif event['kind']=='decision':
            self.latencies.append(float(event['latency_ms']))
        elif event['kind']=='episode_end':
            self.end_result=event['result']; self.sample(); self.done=True

    def sample(self):
        if self.start is None or self.grid is None or self.truth is None or self.done: return
        elapsed=max(0.,self.now()-self.start)
        value=self.coverage.update(self.grid,self.config['map_origin_world'])
        self.final_coverage=value; self.samples+=1
        if value>=self.config['coverage_threshold'] and self.threshold_time is None:
            self.threshold_time=elapsed; self.threshold_path=self.path
        self.writer.writerow([elapsed,value,self.path,*self.truth])
        self.csv.flush()

    def finish(self):
        self.sample()
        policy_result=self.end_result or {}
        valid=bool(policy_result.get('valid') and self.start is not None and self.samples>=2 and
                   self.alignment_valid and self.max_truth_gap<=.5 and
                   time.monotonic()-self.last_truth_wall<2 and time.monotonic()-self.last_contact_wall<2)
        report=dict(schema_version=1,valid=valid,policy=policy_result.get('policy'),
            stop_reason=policy_result.get('stop_reason','missing_episode_end'),
            fixed_budget_s=self.config['budget_s'],coverage_threshold=self.config['coverage_threshold'],
            final_coverage=self.final_coverage,threshold_reached=self.threshold_time is not None,
            time_to_threshold_s=self.threshold_time,distance_to_threshold_m=self.threshold_path,
            threshold_timeout=self.threshold_time is None,
            observed_duration_s=None if self.start is None else max(0.,self.now()-self.start),
            actual_path_m=self.path,collision_episodes=self.collisions.count,
            failed_goals=policy_result.get('failed_goals'),goals=policy_result.get('goals'),
            repeated_target_visits=policy_result.get('repeated_target_visits'),
            repeated_truth_grid_visits=self.repeated,coverage_samples=self.samples,
            decision_latency_ms_mean=float(np.mean(self.latencies)) if self.latencies else None,
            decision_latency_ms_p95=float(np.percentile(self.latencies,95)) if self.latencies else None,
            fixed_alignment_valid=self.alignment_valid,max_truth_gap_s=self.max_truth_gap,
            **self.coverage.summary())
        if not valid: report['error']='Policy invalid or evaluation/reset/alignment/telemetry checks failed'
        (self.out/'evaluation.json').write_text(json.dumps(report,indent=2,allow_nan=False))
        np.savez_compressed(self.out/'evaluation_grid.npz',reachable=self.coverage.reachable,
            unreachable=self.coverage.unreachable,observed=self.coverage.observed,
            occupied=self.coverage.occupied,bounds=np.asarray(self.coverage.bounds),
            resolution=self.coverage.resolution)
        self.csv.close()
        return report

def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--layout',required=True,type=Path)
    parser.add_argument('--config',required=True,type=Path)
    parser.add_argument('--output',required=True,type=Path)
    args,ros_args=parser.parse_known_args()
    rclpy.init(args=ros_args)
    node=Evaluator(json.loads(args.layout.read_text()),json.loads(args.config.read_text()),args.output)
    try:
        while rclpy.ok() and not node.done: rclpy.spin_once(node,timeout_sec=.1)
    except (Exception,KeyboardInterrupt) as exc:
        (args.output/'evaluation_error.json').write_text(json.dumps(dict(error=str(exc) or type(exc).__name__)))
    finally:
        report=node.finish(); node.destroy_node(); rclpy.try_shutdown()
        print(json.dumps(report),flush=True)
