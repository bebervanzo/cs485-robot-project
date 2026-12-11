# pat_sched_naive service
# Taylor BeberVanzo

import os, sys
import rclpy
from rclpy.node import Node
from pat_sched_interfaces.srv import NextWaypointNaive

class PatSchedNaive(Node):
    
    def __init__(self, wp_list=[], start_idx=0):
        super().__init__('pat_sched_naive')
        self.wp_list = wp_list
        self.current = start_idx
        self.srv = self.create_service(NextWaypointNaive, 'next_waypoint', self.next_waypoint_callback)
    
    def next_waypoint_callback(self, request, response):
        response.x = self.wp_list[current[0]]
        response.y = self.wp_list[current[1]]
        self.get_logger().info('waypoint request received')
        if(self.current >= len(wp_list)):
            current = 0
        else:
            current += 1
        
        return response
    
def main(args=None):
    rclpy.init(args=args)
    waypoints = []
    #expects waypoints to be in a .csv (x,y) with a header line
    
    with open(TODO_WAYPOINT_PATH) as f:
        next(f) # expects header
        for idx, line in enumerate(f):
            lineList = line.split(',')
            waypoints.append((float(lineList[0]), float(lineList[1])))
    #todo: read waypoints from file into waypoints[]
    pat_sched_naive = PatSchedNaive(wp_list=waypoints)
    rclpy.spin(pat_sched_naive)
    rclpy.shutdown()
    

if __name__ == '__main__':
    main()
