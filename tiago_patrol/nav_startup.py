import sys
import time
import rclpy
from lifecycle_msgs.srv import GetState, ChangeState
from lifecycle_msgs.msg import Transition
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import QoSProfile, DurabilityPolicy

def main():
    robot = sys.argv[1]
    localization = sys.argv[2] if len(sys.argv) > 2 else "amcl"
    rclpy.init(args=[])
    node = rclpy.create_node('nav_startup', namespace=robot)
    valid = [False]
    def on_map(msg):
        valid[0] = bool(msg.info.width and msg.info.height and len(msg.data) == msg.info.width * msg.info.height)
    sub = node.create_subscription(OccupancyGrid, 'map', on_map, QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    def call(client, req):
        if not client.wait_for_service(timeout_sec=3): return None
        f = client.call_async(req)
        rclpy.spin_until_future_complete(node, f, timeout_sec=15)
        if not f.done():
            client.remove_pending_request(f)
            return None
        return f.result()
    def activate(names):
        for target, transition, expected in [(1, Transition.TRANSITION_CONFIGURE, 2),(2, Transition.TRANSITION_ACTIVATE, 3)]:
            for name in names:
                get = node.create_client(GetState, name+'/get_state')
                change = node.create_client(ChangeState, name+'/change_state')
                deadline = time.monotonic()+120
                while rclpy.ok() and time.monotonic()<deadline:
                    state = call(get, GetState.Request())
                    if state and state.current_state.id == expected: break
                    if state and state.current_state.id == target:
                        req = ChangeState.Request(); req.transition.id = transition
                        call(change, req)
                    time.sleep(.5)
                else: raise RuntimeError(robot+': lifecycle failed for '+name)
                node.get_logger().info(name+' reached state '+str(expected))
                node.destroy_client(get); node.destroy_client(change)
    activate(['map_server'])
    deadline = time.monotonic() + 120
    while rclpy.ok() and not valid[0] and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=.5)
    if not valid[0]: raise RuntimeError(robot + ': prebuilt map unavailable')
    if localization == 'amcl':
        activate(['amcl'])
    activate(['controller_server','smoother_server','planner_server','behavior_server','bt_navigator','waypoint_follower','velocity_smoother'])
    node.destroy_node(); rclpy.shutdown()
if __name__ == '__main__': main()
