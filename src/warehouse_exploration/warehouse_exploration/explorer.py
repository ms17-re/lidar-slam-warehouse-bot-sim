"""Observed-map target selection and action execution. No ground-truth subscription."""
import argparse
import json
import math
import time
from pathlib import Path
import numpy as np
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.time import Time
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import PoseStamped,Twist
from nav_msgs.msg import OccupancyGrid,Odometry
from nav2_msgs.action import NavigateToPose,ComputePathToPose
from lifecycle_msgs.srv import GetState
from ros_gz_interfaces.msg import Contacts
from std_msgs.msg import String
from tf2_ros import Buffer,TransformListener,TransformException
from warehouse_benchmark.metrics import CollisionEpisodes
from warehouse_exploration.frontiers import FEATURES,candidates,choose,frontier_mask
from warehouse_exploration.goal_state import GoalState
from warehouse_exploration.ros_support import MAP_QOS,EVENT_QOS,grid_from_message,yaw,nonfloor_contact

class Explorer(Node):
    def __init__(self,config,out,policy,model):
        super().__init__('warehouse_explorer',parameter_overrides=[Parameter('use_sim_time',value=True)])
        self.config,self.out,self.policy=config,out,policy
        self.grid=None; self.speed=0.; self.last_contact_wall=0.
        self.clock_previous=None; self.clock_progress=time.monotonic()
        self.contacts_count=CollisionEpisodes()
        self.start=None; self.history=[]; self.decisions=0
        self.buffer=Buffer(); self.listener=TransformListener(self.buffer,self)
        self.navigate=ActionClient(self,NavigateToPose,'navigate_to_pose')
        self.planner=ActionClient(self,ComputePathToPose,'compute_path_to_pose')
        self.events=self.create_publisher(String,'/exploration/events',EVENT_QOS)
        self.stop=self.create_publisher(Twist,'/cmd_vel',10)
        self.subs=[self.create_subscription(OccupancyGrid,'/map',self.on_map,MAP_QOS),
                   self.create_subscription(Odometry,'/odom',self.on_odom,qos_profile_sensor_data),
                   self.create_subscription(Contacts,'/benchmark/contacts',self.on_contact,qos_profile_sensor_data)]
        self.state=GoalState()
        self.model=None
        if policy=='learned':
            from warehouse_exploration.learning import NumpyPolicy
            self.model=NumpyPolicy(model)
        self.decision_file=(out/'decisions.jsonl').open('w')
        self.outcome_file=(out/'outcomes.jsonl').open('w')
        self.active_handle=None

    def now(self): return self.get_clock().now().nanoseconds/1e9
    def elapsed(self): return 0. if self.start is None else self.now()-self.start
    def on_map(self,msg): self.grid=grid_from_message(msg)
    def on_odom(self,msg): self.speed=msg.twist.twist.linear.x
    def on_contact(self,msg):
        self.last_contact_wall=time.monotonic()
        if self.start is not None: self.contacts_count.update(self.now(),nonfloor_contact(msg))

    def pose(self):
        t=self.buffer.lookup_transform('map','base_footprint',Time())
        return (t.transform.translation.x,t.transform.translation.y,yaw(t.transform.rotation))

    def pump(self):
        rclpy.spin_once(self,timeout_sec=.02)
        now=self.now()
        if self.clock_previous is not None and now<self.clock_previous:
            raise RuntimeError('Simulation clock moved backwards')
        if self.clock_previous is None or now>self.clock_previous:
            self.clock_progress=time.monotonic()
        self.clock_previous=now
        if self.start is not None and time.monotonic()-self.clock_progress>10:
            raise RuntimeError('Simulation clock stalled')
        if self.start is not None and time.monotonic()-self.last_contact_wall>2:
            raise RuntimeError('Contact telemetry lost')

    def wait(self,predicate,timeout):
        end=time.monotonic()+timeout
        while rclpy.ok() and time.monotonic()<end:
            self.pump()
            if predicate(): return True
        return False

    def emit(self,kind,**fields):
        payload=dict(kind=kind,sim_s=self.now(),elapsed_s=self.elapsed())
        payload.update(fields)
        self.events.publish(String(data=json.dumps(payload,allow_nan=False)))
        return payload

    def active(self,name):
        client=self.create_client(GetState,'/'+name+'/get_state')
        end=time.monotonic()+90
        try:
            while time.monotonic()<end:
                if not self.wait(client.service_is_ready,2): continue
                request=client.call_async(GetState.Request())
                if self.wait(request.done,3) and request.result().current_state.id==3: return
            raise RuntimeError(name+' did not become active')
        finally: self.destroy_client(client)

    def initialize(self):
        def ready():
            if self.now()<=0 or self.grid is None or time.monotonic()-self.last_contact_wall>1:
                return False
            try: self.pose(); return True
            except TransformException: return False
        if not self.wait(ready,120): raise RuntimeError('Map, map TF, clock or contacts unavailable')
        self.active('planner_server'); self.active('bt_navigator')
        if not self.wait(lambda:self.navigate.server_is_ready() and self.planner.server_is_ready(),30):
            raise RuntimeError('Navigation/planning action server unavailable')

    def stamped(self,pose):
        msg=PoseStamped(); msg.header.frame_id='map'; msg.header.stamp=self.get_clock().now().to_msg()
        msg.pose.position.x,msg.pose.position.y=float(pose[0]),float(pose[1])
        msg.pose.orientation.z,msg.pose.orientation.w=math.sin(pose[2]/2),math.cos(pose[2]/2)
        return msg

    def check_path(self,item):
        goal=ComputePathToPose.Goal(); goal.goal=self.stamped(item['pose'])
        goal.use_start=False; goal.planner_id='GridBased'
        request=self.planner.send_goal_async(goal)
        if not self.wait(request.done,5): raise RuntimeError('Path acknowledgement timeout')
        handle=request.result()
        if not handle.accepted: return False,'rejected'
        result=handle.get_result_async()
        if not self.wait(result.done,5):
            cancel=handle.cancel_goal_async()
            if not self.wait(cancel.done,5) or not self.wait(result.done,5):
                raise RuntimeError('Planner cancellation unconfirmed')
            return False,'timeout'
        terminal=result.result()
        poses=terminal.result.path.poses
        if terminal.status!=4 or getattr(terminal.result,'error_code',0)!=0 or not poses:
            return False,'no_path'
        point=poses[-1].pose.position
        if math.hypot(point.x-item['pose'][0],point.y-item['pose'][1])>.3:
            return False,'incomplete_path'
        length=sum(math.hypot(b.pose.position.x-a.pose.position.x,b.pose.position.y-a.pose.position.y)
                   for a,b in zip(poses,poses[1:]))
        item['features'][0]=float(length)
        return True,'reachable'

    def run_goal(self,item):
        self.state.request()
        request=self.navigate.send_goal_async(NavigateToPose.Goal(pose=self.stamped(item['pose'])))
        if not self.wait(request.done,5): raise RuntimeError('Goal acknowledgement timeout')
        handle=request.result(); self.state.accepted(handle.accepted)
        if not handle.accepted: return dict(outcome='rejected',goal_elapsed_s=0.,terminal_status=None)
        self.active_handle=handle
        result=handle.get_result_async(); start=self.now(); wall=time.monotonic()
        reason=''
        while rclpy.ok() and not result.done():
            self.pump()
            duration=self.now()-start
            if time.monotonic()-wall>600: raise RuntimeError('Goal wall watchdog')
            if self.contacts_count.count: reason='collision'
            elif self.elapsed()>=self.config['budget_s']: reason='budget'
            elif duration>=self.config['goal_timeout_s']: reason='timeout'
            elif duration>=self.config['replan_interval_s']: reason='replan'
            elif duration>2 and self.grid is not None:
                r,c=self.grid.index(*item['pose'][:2])
                if not (0<=r<self.grid.cells.shape[0] and 0<=c<self.grid.cells.shape[1]
                        and 0<=self.grid.cells[r,c]<=25): reason='target_invalidated'
            if reason: break
        if reason and not result.done():
            self.state.cancel(reason)
            cancel=handle.cancel_goal_async()
            if not self.wait(cancel.done,5) or not self.wait(result.done,5):
                raise RuntimeError('Goal cancellation unconfirmed')
        if not result.done(): raise RuntimeError('Navigation interrupted without terminal result')
        terminal=result.result()
        outcome=self.state.terminal(terminal.status)
        if reason=='collision': outcome='collision'
        self.active_handle=None
        return dict(outcome=outcome,goal_elapsed_s=self.now()-start,
                    terminal_status=terminal.status,cancel_reason=reason,
                    nav2_error_code=getattr(terminal.result,'error_code',None))

    def execute(self):
        self.initialize(); self.start=self.now()
        self.emit('episode_start',policy=self.policy,robot_pose_map=list(self.pose()),
                  feature_names=list(FEATURES))
        no_target_since=None
        report=dict(valid=True,policy=self.policy,stop_reason='budget')
        while rclpy.ok() and self.elapsed()<self.config['budget_s']:
            self.pump()
            if self.contacts_count.count: report['stop_reason']='collision'; break
            pose=self.pose(); snapshot=self.grid
            begin=time.perf_counter()
            items,reason=candidates(snapshot,pose,self.elapsed(),self.speed,self.history,self.config)
            mask=[]
            for item in items:
                if self.elapsed()>=self.config['budget_s']: break
                reachable,status=self.check_path(item)
                item['planner_status']=status; mask.append(reachable)
            items=items[:len(mask)]
            selected=(self.model.choose(items,mask) if self.model else choose(items,mask,self.policy))
            latency=(time.perf_counter()-begin)*1000
            decision=dict(schema_version=1,decision_id=self.decisions,sim_s=self.now(),
                elapsed_s=self.elapsed(),map_sha256=snapshot.fingerprint(),
                robot_pose_map=list(pose),feature_names=list(FEATURES),candidates=items,
                mask=mask,selected_index=selected,policy=self.policy,decision_latency_ms=latency)
            self.decision_file.write(json.dumps(decision,allow_nan=False)+'\n'); self.decision_file.flush()
            self.decisions+=1
            self.emit('decision',decision_id=decision['decision_id'],latency_ms=latency,
                      candidates=len(items),reachable_candidates=sum(mask),selected=selected)
            if selected is None:
                if no_target_since is None: no_target_since=self.elapsed()
                # Temporary blacklisting is not permanent frontier exhaustion.
                cooldown=any(self.elapsed()-h['elapsed_s'] <
                    (self.config['failure_cooldown_s'] if h['outcome']!='succeeded'
                     else self.config['visit_cooldown_s']) for h in self.history)
                if self.elapsed()-no_target_since>=self.config['no_frontier_patience_s'] and not cooldown:
                    report['stop_reason']=reason if not items else 'no_planner_reachable_frontier'
                    break
                start=self.now()
                self.wait(lambda:self.now()-start>=self.config['decision_period_s'],20)
                continue
            no_target_since=None
            item=items[selected]; outcome=self.run_goal(item)
            history=dict(pose=item['pose'],elapsed_s=self.elapsed(),**outcome)
            self.history.append(history)
            record=dict(decision_id=decision['decision_id'],**history)
            self.outcome_file.write(json.dumps(record,allow_nan=False)+'\n'); self.outcome_file.flush()
            self.emit('goal_outcome',**record)
            if outcome['outcome']=='collision': report['stop_reason']='collision'; break
        report.update(elapsed_s=self.elapsed(),decisions=self.decisions,goals=len(self.history),
            failed_goals=sum(h['outcome']!='succeeded' for h in self.history),
            collision_episodes=self.contacts_count.count,
            repeated_target_visits=sum(any(math.hypot(h['pose'][0]-p['pose'][0],h['pose'][1]-p['pose'][1])<.65
                for p in self.history[:i]) for i,h in enumerate(self.history)))
        return report

def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--config',required=True,type=Path)
    parser.add_argument('--output',required=True,type=Path)
    parser.add_argument('--policy',choices=('nearest','teacher','learned'),default='teacher')
    parser.add_argument('--model',default='')
    args,ros_args=parser.parse_known_args()
    args.output.mkdir(parents=True,exist_ok=True)
    config=json.loads(args.config.read_text())
    rclpy.init(args=ros_args); node=None
    report=dict(valid=False,policy=args.policy)
    try:
        node=Explorer(config,args.output,args.policy,args.model)
        report=node.execute()
    except (Exception,KeyboardInterrupt) as exc:
        report.update(error=str(exc) or type(exc).__name__,stop_reason='infrastructure_error')
    finally:
        if node is not None:
            if rclpy.ok():
                node.stop.publish(Twist())
                node.emit('episode_end',result=report)
                end=time.monotonic()+.3
                while rclpy.ok() and time.monotonic()<end:
                    rclpy.spin_once(node,timeout_sec=.02)
            node.decision_file.close(); node.outcome_file.close()
            node.destroy_node()
        (args.output/'exploration.json').write_text(json.dumps(report,indent=2,allow_nan=False))
        rclpy.try_shutdown()
    raise SystemExit(0 if report['valid'] else 2)
