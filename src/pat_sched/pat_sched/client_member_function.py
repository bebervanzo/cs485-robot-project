# pat_sched client
# Taylor BeberVanzo

import sys
import rclpy
from rclpy.node import Node
from pat_sched_interfaces.srv import NextWaypoint

class PatSchedAsync(Node):
    
    def __init__(self):
        super().__init__('pat_sched_async')
        self.cli = self.create_client(NextWaypoint, 'next_waypoint')
        while not self.cli.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('service unavailable, waiting...')
        self.req = NextWaypoint.Request()
        
    def send_request(self):
        return self.cli.call_async(self.req)
    
def main():
    rclpy.init()

    pat_sched_client = PatSchedAsync()
    future = pat_sched_client.send_request()
    rclpy.spin_until_future_complete(pat_sched_client, future)
    response = future.result()
    pat_sched_client.get_logger().info('Next Waypoint:(%d, %d)' % response.x, response.y)

    pat_sched_client.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
