#!/usr/bin/env python3
"""Simulation-only localization. Never extrapolate or restamp stale inputs."""
import math
from collections import deque
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped
from tf2_ros import Buffer, TransformListener, TransformBroadcaster, TransformException

def yaw(q):
    return math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))

def map_odom(gx,gy,ga,ox,oy,oa):
    a=ga-oa
    return gx-math.cos(a)*ox+math.sin(a)*oy, gy-math.sin(a)*ox-math.cos(a)*oy,a

class Localizer(Node):
    def __init__(self):
        super().__init__('ground_truth_localizer')
        self.buffer=Buffer(node=self)
        self.listener=TransformListener(self.buffer,self)
        self.broadcaster=TransformBroadcaster(self)
        self.pending=deque(maxlen=30)
        self.last=-1
        self.sub=self.create_subscription(Odometry,'ground_truth_odom',self.receive,qos_profile_sensor_data)
        self.timer=self.create_timer(.05,self.tick)
    def receive(self,m):
        if m.header.frame_id=='world' and m.child_frame_id=='base_footprint': self.pending.append(m)
    def tick(self):
        now=self.get_clock().now().nanoseconds
        if not now: return
        if now<self.last: self.last=-1; self.pending.clear(); return
        for m in reversed(self.pending):
            stamp=Time.from_msg(m.header.stamp)
            if stamp.nanoseconds<=self.last or not 0<=now-stamp.nanoseconds<=500000000: continue
            try: o=self.buffer.lookup_transform('odom','base_footprint',stamp).transform
            except TransformException: continue
            p=m.pose.pose
            x,y,a=map_odom(p.position.x,p.position.y,yaw(p.orientation),o.translation.x,o.translation.y,yaw(o.rotation))
            if not all(map(math.isfinite,(x,y,a))): continue
            t=TransformStamped(); t.header.stamp=m.header.stamp; t.header.frame_id='map'; t.child_frame_id='odom'
            t.transform.translation.x=x; t.transform.translation.y=y
            t.transform.rotation.z=math.sin(a/2); t.transform.rotation.w=math.cos(a/2)
            self.broadcaster.sendTransform(t); self.last=stamp.nanoseconds; break

def main():
    rclpy.init(); n=Localizer()
    try: rclpy.spin(n)
    except KeyboardInterrupt: pass
    finally:
        n.destroy_node()
        if rclpy.ok(): rclpy.shutdown()
if __name__=='__main__': main()
