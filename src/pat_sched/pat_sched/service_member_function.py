# pat_sched service v2.0
# Taylor BeberVanzo

import os, sys, time
import rclpy
from rclpy.node import Node
from pat_sched_interfaces.srv import NextWaypoint

class PatSched(Node):
    
    def __init__(self, wp_dict=[], start_idx=0):
        super().__init__('pat_sched')
        self.wp_dict = wp_dict
        self.current = start_idx
        self.srv = self.create_service(NextWaypoint, 'next_waypoint', self.next_waypoint_callback)
        self.robots = {}    #robot_name:last_wp_tuple


    # string name
    # ---
    # float64 x
    # float64 y
    def next_waypoint_callback(self, request, response):
        temp_wp = min(self.wp_dict, key=wp_dict.get) # least recent time
        response.x = temp_wp[0]
        response.y = temp_wp[1]

        # this lets us save the most recent visit, as opposed to most recent
        # assignment for each waypoint. ie the whole point of this modification
        if(request.name in robots):
            self.wp_dict[robots[request.name]] = time.time()

        self.robots[request.name] = temp_wp
        self.get_logger().info('waypoint request received from ' + request.name)
        return response
    
def main(args=None):
    rclpy.init(args=args)
    waypoints = {}

    #expects waypoints to be in a .csv (x,y) with a header line
    with open(TODO_WAYPOINT_PATH) as f:
        next(f)
        for idx, line in enumerate(f):
            lineList = line.split(',')
            waypoints[(float(lineList[0]), float(lineList[1]))] = time.time() + len(waypoints)
            # wow that's cursed. anyways
            # len(waypoints) ensures unique initial time values

    pat_sched = PatSched(wp_dict=waypoints)
    rclpy.spin(pat_sched)
    rclpy.shutdown()
    

if __name__ == '__main__':
    main()
