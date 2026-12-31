"""ROS message adapters; geometry and selection remain separately testable."""
import math
import numpy as np
from rclpy.qos import QoSProfile,DurabilityPolicy,ReliabilityPolicy
from warehouse_exploration.frontiers import Grid

MAP_QOS=QoSProfile(depth=1,reliability=ReliabilityPolicy.RELIABLE,
                   durability=DurabilityPolicy.TRANSIENT_LOCAL)
EVENT_QOS=QoSProfile(depth=100,reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL)

def yaw(q):
    return math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))

def grid_from_message(msg):
    return Grid(np.asarray(msg.data,dtype=np.int16).reshape(msg.info.height,msg.info.width).copy(),
                float(msg.info.resolution),(msg.info.origin.position.x,msg.info.origin.position.y,
                                            yaw(msg.info.origin.orientation)))

def nonfloor_contact(msg):
    for contact in msg.contacts:
        names=(contact.collision1.name,contact.collision2.name)
        if not all(names): raise RuntimeError('Contact names missing')
        if not any('ground_plane::' in name for name in names): return True
    return False
