#!/usr/bin/env python3
"""One namespaced Nav2 patrol; coordinates are expressed in the prebuilt map."""

import time, math, csv
from tiago_patrol.routes import make_route
from ament_index_python.packages import get_package_share_directory
from pathlib import Path
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data

import rclpy
from geometry_msgs.msg import PoseStamped
from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from rclpy.executors import ExternalShutdownException
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener, TransformException

# Nav2 nodes that must be ACTIVE before a goal can be accepted.
NAV2_NODES = ["controller_server", "planner_server", "bt_navigator"]
MAX_CONSECUTIVE_FAILURES = 3
LOG_EVERY_S = 5.0


def wait_for_nav2(nav):
    """Wait until the Nav2 lifecycle nodes are active (does not need AMCL)."""
    clients = {n: nav.create_client(GetState, f"{n}/get_state") for n in NAV2_NODES}
    pending = list(NAV2_NODES)
    last_log = 0.0
    deadline = time.monotonic() + 900
    while rclpy.ok() and pending and time.monotonic() < deadline:
        for name in list(pending):
            client = clients[name]
            if not client.service_is_ready():
                continue
            future = client.call_async(GetState.Request())
            rclpy.spin_until_future_complete(nav, future, timeout_sec=1.0)
            if future.done() and future.result() is not None:
                if future.result().current_state.id == State.PRIMARY_STATE_ACTIVE:
                    nav.get_logger().info(f"{name} is active")
                    pending.remove(name)
        if pending and time.monotonic() - last_log > LOG_EVERY_S:
            last_log = time.monotonic()
            nav.get_logger().warn(
                f"Still waiting for Nav2 nodes to become active: {pending}. "
                "If this never clears, Nav2 bringup is failing; read the "
                "controller_server / lifecycle_manager lines above.")
        rclpy.spin_once(nav, timeout_sec=0.5)
    if pending: raise RuntimeError(f"Nav2 startup incomplete: {pending}")


def wait_for_sim_time_and_tf(nav, tf_buffer, base_frame):
    """Wait for /clock, then for map -> odom -> base frame to exist."""
    last_log = 0.0
    deadline = time.monotonic() + 180
    while rclpy.ok() and time.monotonic() < deadline:
        rclpy.spin_once(nav, timeout_sec=0.2)
        if nav.get_clock().now().nanoseconds <= 0:
            problem = "no /clock yet (simulation time is still 0)"
        elif not tf_buffer.can_transform("odom", base_frame, Time()):
            problem = f"no odom -> {base_frame} (base controller / odometry not publishing TF)"
        elif not tf_buffer.can_transform("map", base_frame, Time()):
            problem = f"no map -> {base_frame} (localization not publishing map -> odom)"
        else:
            nav.get_logger().info(f"TF ready: map -> {base_frame}")
            return
        if time.monotonic() - last_log > LOG_EVERY_S:
            last_log = time.monotonic()
            nav.get_logger().warn(f"Waiting: {problem}")
    raise RuntimeError("Timed out waiting for simulation clock and TF")


def make_pose(nav, x, y):
    pose = PoseStamped()
    pose.header.frame_id = "map"
    pose.header.stamp = nav.get_clock().now().to_msg()
    pose.pose.position.x = float(x)
    pose.pose.position.y = float(y)
    pose.pose.orientation.w = 1.0  # a zero quaternion is invalid and gets rejected
    return pose


def fresh_pose(nav, tf_buffer, base_frame):
    try:
        now = nav.get_clock().now().nanoseconds / 1e9
        for parent, child in [('map', 'odom'), ('odom', base_frame)]:
            t = tf_buffer.lookup_transform(parent, child, Time())
            stamp = t.header.stamp.sec + t.header.stamp.nanosec / 1e9
            if not -1.5 <= now - stamp <= 2.0:
                return None
        return tf_buffer.lookup_transform('map', base_frame, Time()).transform.translation
    except TransformException:
        return None


def patrol(nav, route, tf_buffer, base_frame, results_dir, ground_truth_tolerance):
    robot = nav.get_namespace().strip('/')
    truth = [None]
    sub = nav.create_subscription(Odometry, 'ground_truth_odom', lambda m: truth.__setitem__(0,m), qos_profile_sensor_data)
    folder = Path(results_dir).expanduser()
    folder.mkdir(parents=True, exist_ok=True)
    output = folder / (robot + '_' + time.strftime('%Y%m%d_%H%M%S') + '.csv')
    pending = list(dict.fromkeys(route))
    reached = set()
    def ground():
        m=truth[0]
        if m is None or m.header.frame_id != 'world': return None
        age=(nav.get_clock().now().nanoseconds-Time.from_msg(m.header.stamp).nanoseconds)/1e9
        return m.pose.pose.position if 0<=age<=2 else None
    with output.open('w',newline='') as f:
        writer=csv.writer(f);writer.writerow(['robot','attempt','goal_x','goal_y','result','estimated_x','estimated_y','world_x','world_y','sim_seconds','wall_seconds','world_error_m']);f.flush()
        for attempt in range(1,4):
            for x,y in pending[:]:
                if not rclpy.ok(): return 1
                rclpy.spin_once(nav,timeout_sec=.2)
                start=nav.get_clock().now().nanoseconds; wall=time.monotonic(); result='no_path'
                pose=fresh_pose(nav,tf_buffer,base_frame)
                if pose is None: result='stale_localization'
                else:
                    goal=make_pose(nav,x,y)
                    path=nav.getPath(goal,goal,use_start=False)
                    if path is not None and path.poses and nav.goToPose(make_pose(nav,x,y)):
                        result='failed'; cancelled=False; anchor=ground(); progress_at=start
                        while rclpy.ok() and not nav.isTaskComplete():
                            if ground_truth_tolerance == .50:
                                current=ground(); tick=nav.get_clock().now().nanoseconds
                                if current is not None and (anchor is None or math.hypot(current.x-anchor.x,current.y-anchor.y)>=.10):
                                    anchor=current; progress_at=tick
                                if tick-progress_at>60e9:
                                    result='stuck_no_translation'; nav.cancelTask(); cancelled=True; break
                            if fresh_pose(nav,tf_buffer,base_frame) is None or (nav.get_clock().now().nanoseconds-start)/1e9>180 or time.monotonic()-wall>900:
                                nav.cancelTask(); cancelled=True; break
                        if cancelled:
                            deadline=time.monotonic()+15
                            while rclpy.ok() and not nav.isTaskComplete() and time.monotonic()<deadline: pass
                            if not nav.isTaskComplete():
                                actual=ground(); pose=fresh_pose(nav,tf_buffer,base_frame)
                                writer.writerow([robot,attempt,x,y,'cancel_timeout',pose.x if pose else '',pose.y if pose else '',
                                    actual.x if actual else '',actual.y if actual else '',(nav.get_clock().now().nanoseconds-start)/1e9,
                                    time.monotonic()-wall,math.hypot(actual.x-x,actual.y-y) if actual else ''])
                                f.flush()
                                nav.get_logger().error('Cancellation not acknowledged; ending patrol without sending another goal')
                                return 1
                        rclpy.spin_once(nav,timeout_sec=.2)
                        pose=fresh_pose(nav,tf_buffer,base_frame); actual=ground()
                        if not cancelled and nav.getResult()==TaskResult.SUCCEEDED and pose is not None and math.hypot(pose.x-x,pose.y-y)<=.30:
                            if actual is not None and math.hypot(actual.x-x,actual.y-y)<=ground_truth_tolerance: result='verified'
                            else: result='ground_truth_unverified'
                actual=ground(); pose=fresh_pose(nav,tf_buffer,base_frame)
                writer.writerow([robot,attempt,x,y,result,pose.x if pose else '',pose.y if pose else '',actual.x if actual else '',actual.y if actual else '',(nav.get_clock().now().nanoseconds-start)/1e9,time.monotonic()-wall,math.hypot(actual.x-x,actual.y-y) if actual else ""]);f.flush()
                if result=='verified':
                    reached.add((x,y));pending.remove((x,y));nav.get_logger().info(f'WAYPOINT REACHED {(x,y)} verified {len(reached)}/{len(route)}')
                else: nav.get_logger().warn(f'Waypoint {(x,y)}: {result}')
            if not pending: break
            for _ in range(10):
                if rclpy.ok(): rclpy.spin_once(nav,timeout_sec=.2)
        nav.get_logger().info(f'PATROL FINISHED {len(reached)}/{len(route)} verified; results {output}')
    return 0 if not pending else 1

def main():
    rclpy.init()
    nav = BasicNavigator()  # namespace + use_sim_time come from --ros-args
    nav.declare_parameter("base_frame", "base_footprint")
    nav.declare_parameter("robots", 2)
    nav.declare_parameter("seed", -1)
    nav.declare_parameter("results_dir", str(Path.home() / "tiago_results"))
    nav.declare_parameter("localization", "amcl")
    base_frame = nav.get_parameter("base_frame").value
    tf_buffer = Buffer(node=nav)
    tf_listener = TransformListener(tf_buffer, nav)

    code = 0
    try:
        robot = nav.get_namespace().strip("/")
        path = Path(get_package_share_directory("tiago_patrol")) / "config" / "valid_waypoints.csv"
        route = make_route(path, robot, nav.get_parameter("robots").value,
                           nav.get_parameter("seed").value)
        nav.get_logger().info(f"Patrol node up for {robot}; randomized route: {route}")
        tolerance = .50 if nav.get_parameter("localization").value == "ground_truth" else .35
        wait_for_nav2(nav)
        wait_for_sim_time_and_tf(nav, tf_buffer, base_frame)
        code = patrol(nav, route, tf_buffer, base_frame, nav.get_parameter("results_dir").value, tolerance)
    except (KeyboardInterrupt, ExternalShutdownException):
        try:
            nav.cancelTask()
        except Exception:
            pass
    finally:
        tf_listener.unregister()
        nav.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return code


if __name__ == "__main__":
    raise SystemExit(main())
