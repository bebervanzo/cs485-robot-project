#!/usr/bin/env python3
"""Fail-closed velocity gate for the simulated TIAGo, not a certified safety system."""
import math
import time
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import OccupancyGrid
from tf2_ros import Buffer, TransformListener, TransformException

class Guard(Node):
    def __init__(self):
        super().__init__('velocity_guard')
        self.buffer = Buffer(node=self)
        self.listener = TransformListener(self.buffer,self)
        self.scan = None
        self.scan_at = self.cmd_at = self.cost_at = -1e9
        self.cmd = Twist()
        self.create_subscription(LaserScan,'scan_raw',self.on_scan,qos_profile_sensor_data)
        self.create_subscription(Twist,'cmd_vel',self.on_cmd,10)
        self.create_subscription(OccupancyGrid,'local_costmap/costmap',self.on_cost,10)
        self.pub = self.create_publisher(Twist,'mobile_base_controller/cmd_vel_unstamped',10)
        self.create_timer(.05,self.tick)
        self.last_reason = ''
    def on_scan(self,msg):
        self.scan=msg; self.scan_at=self.get_clock().now().nanoseconds / 1e9
    def on_cmd(self,msg):
        self.cmd=msg; self.cmd_at=self.get_clock().now().nanoseconds / 1e9
    def on_cost(self,msg):
        if msg.info.width and msg.info.height: self.cost_at=self.get_clock().now().nanoseconds / 1e9
    def stop(self,reason):
        self.pub.publish(Twist())
        if reason != self.last_reason:
            self.get_logger().info('Velocity held: '+reason)
            self.last_reason=reason
    def tick(self):
        now=self.get_clock().now().nanoseconds / 1e9
        if not 0 <= now-self.cmd_at <= .5: return self.stop('no recent command')
        if self.scan is None or not 0 <= now-self.scan_at <= 1.0: return self.stop('no recent laser scan')
        if not 0 <= now-self.cost_at <= 2.0: return self.stop('no recent local costmap')
        scan=self.scan
        if not 0 <= now-Time.from_msg(scan.header.stamp).nanoseconds/1e9 <= 1.0: return self.stop("stale laser stamp")
        try:
            for parent, child in [('map','odom'), ('odom','base_footprint')]:
                transform = self.buffer.lookup_transform(parent,child,Time())
                stamp = transform.header.stamp.sec + transform.header.stamp.nanosec / 1e9
                if not -1.5 <= now-stamp <= 2.0:
                    return self.stop('stale localization or odometry transform')
            self.buffer.lookup_transform('map','base_footprint',Time())
            tf=self.buffer.lookup_transform('base_footprint',scan.header.frame_id,Time.from_msg(scan.header.stamp)).transform
        except TransformException: return self.stop('missing map or laser transform')
        q=tf.rotation; yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
        v=max(-.12,min(.25,self.cmd.linear.x)); w=max(-.6,min(.6,self.cmd.angular.z))
        if not math.isfinite(v) or not math.isfinite(w): return self.stop('invalid velocity')
        # Circular base swept along the commanded arc, not a wide rectangle.
        # Reverse is still forbidden without rear coverage.
        coverage=0; direction=0 if v>=0 else math.pi
        horizon=.35+abs(v)/.5
        centers=[]
        for j in range(1, 9):
            t=horizon*j/8
            centers.append((v*t,0.) if abs(w)<1e-5 else
                           (v/w*math.sin(w*t),v/w*(1-math.cos(w*t))))
        for i,r in enumerate(scan.ranges):
            a=scan.angle_min+i*scan.angle_increment+yaw
            rel=math.atan2(math.sin(a-direction),math.cos(a-direction))
            if abs(rel)<.45 and (math.isinf(r) and r>0 or math.isfinite(r) and scan.range_min<=r<=scan.range_max): coverage+=1
            if not math.isfinite(r) or not scan.range_min<=r<=scan.range_max: continue
            x=tf.translation.x+r*math.cos(a); y=tf.translation.y+r*math.sin(a)
            if abs(v)>.01 and any(math.hypot(x-cx,y-cy)<.36 for cx,cy in centers):
                return self.stop('obstacle in swept base clearance')
            if abs(w)>.01 and abs(v)<=.01 and math.hypot(x,y)<.34:
                return self.stop('obstacle in turning clearance')
        if abs(v)>.01 and coverage<3: return self.stop('insufficient laser coverage in travel direction')
        out=Twist(); out.linear.x=v; out.angular.z=w; self.pub.publish(out); self.last_reason=''

def main():
    rclpy.init(); node=Guard()
    try: rclpy.spin(node)
    except KeyboardInterrupt: pass
    finally:
        if rclpy.ok(): node.pub.publish(Twist()); node.destroy_node(); rclpy.shutdown()
if __name__=='__main__': main()
