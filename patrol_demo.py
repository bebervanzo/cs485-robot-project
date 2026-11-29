#!/usr/bin/env python3
"""Patrol a route with Nav2 (+ slam_toolbox). One process drives one robot.

Run bare for a single robot (stock TIAGO sim), or with a namespace for the
two-robot launcher:

    python3 patrol_demo.py --ros-args -p use_sim_time:=true
    python3 patrol_demo.py --ros-args -r __ns:=/tiago1 -p use_sim_time:=true \
        -r /tf:=tf -r /tf_static:=tf_static

Waypoints are metres in the robot's own `map` frame. With slam_toolbox the map
origin is where the robot STARTED and +x is the direction it was facing, so
(1.0, 0.0) means "one metre straight ahead of where I spawned". Keep points in
space the lidar has already seen and that is free of furniture.
"""

import time

import rclpy
from geometry_msgs.msg import PoseStamped
from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from rclpy.executors import ExternalShutdownException
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener

# Edit these. Each robot has its own map frame, so the same numbers mean
# different places in the Gazebo world. These routes head in opposite
# directions (tiago1 spawns at y=-0.7, tiago2 at y=+0.7) so they don't meet.
ROUTES = {
    "tiago1": [(1.0, 0.0), (1.0, -1.0), (0.0, -1.0), (0.0, 0.0)],
    "tiago2": [(1.0, 0.0), (1.0, 1.0), (0.0, 1.0), (0.0, 0.0)],
    "default": [(1.0, 0.0), (1.0, 1.0), (0.0, 1.0), (0.0, 0.0)],
}

# Nav2 nodes that must be ACTIVE before a goal can be accepted.
NAV2_NODES = ["controller_server", "planner_server", "bt_navigator"]
MAX_CONSECUTIVE_FAILURES = 3
LOG_EVERY_S = 5.0


def wait_for_nav2(nav):
    """Wait until the Nav2 lifecycle nodes are active (does not need AMCL)."""
    clients = {n: nav.create_client(GetState, f"{n}/get_state") for n in NAV2_NODES}
    pending = list(NAV2_NODES)
    last_log = 0.0
    while rclpy.ok() and pending:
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


def wait_for_sim_time_and_tf(nav, tf_buffer, base_frame):
    """Wait for /clock, then for map -> odom -> base frame to exist."""
    last_log = 0.0
    while rclpy.ok():
        rclpy.spin_once(nav, timeout_sec=0.2)
        if nav.get_clock().now().nanoseconds <= 0:
            problem = "no /clock yet (simulation time is still 0)"
        elif not tf_buffer.can_transform("odom", base_frame, Time()):
            problem = f"no odom -> {base_frame} (base controller / odometry not publishing TF)"
        elif not tf_buffer.can_transform("map", base_frame, Time()):
            problem = f"no map -> {base_frame} (slam_toolbox not publishing map -> odom)"
        else:
            nav.get_logger().info(f"TF ready: map -> {base_frame}")
            return
        if time.monotonic() - last_log > LOG_EVERY_S:
            last_log = time.monotonic()
            nav.get_logger().warn(f"Waiting: {problem}")


def make_pose(nav, x, y):
    pose = PoseStamped()
    pose.header.frame_id = "map"
    pose.header.stamp = nav.get_clock().now().to_msg()
    pose.pose.position.x = float(x)
    pose.pose.position.y = float(y)
    pose.pose.orientation.w = 1.0  # a zero quaternion is invalid and gets rejected
    return pose


def patrol(nav, route):
    failures = 0
    lap = 0
    while rclpy.ok():
        lap += 1
        poses = [make_pose(nav, x, y) for x, y in route]
        nav.get_logger().info(f"Lap {lap}: sending {len(poses)} poses {route}")
        if not nav.goThroughPoses(poses):
            nav.get_logger().error("Nav2 rejected the goal (check frame/orientation/goal in free space)")
            return 1

        last_log = 0.0
        while rclpy.ok() and not nav.isTaskComplete():  # spins the node while waiting
            if time.monotonic() - last_log > LOG_EVERY_S:
                last_log = time.monotonic()
                fb = nav.getFeedback()
                if fb is not None:
                    nav.get_logger().info(
                        f"  poses left: {fb.number_of_poses_remaining}, "
                        f"distance left: {fb.distance_remaining:.2f} m, "
                        f"recoveries: {fb.number_of_recoveries}")
        if not rclpy.ok():
            return 0

        result = nav.getResult()
        if result == TaskResult.SUCCEEDED:
            failures = 0
            nav.get_logger().info(f"Lap {lap} complete. Repeating.")
        elif result == TaskResult.CANCELED:
            nav.get_logger().warn("Patrol was canceled. Exiting.")
            return 1
        else:
            failures += 1
            nav.get_logger().error(
                f"Lap {lap} failed ({failures}/{MAX_CONSECUTIVE_FAILURES}). "
                "Usually a waypoint in unknown space, inside an obstacle, or blocked by the other robot.")
            if failures >= MAX_CONSECUTIVE_FAILURES:
                return 1
            time.sleep(2.0)
    return 0


def main():
    rclpy.init()
    nav = BasicNavigator()  # namespace + use_sim_time come from --ros-args
    nav.declare_parameter("base_frame", "base_footprint")
    base_frame = nav.get_parameter("base_frame").value
    tf_buffer = Buffer(node=nav)
    tf_listener = TransformListener(tf_buffer, nav)

    code = 0
    try:
        robot = nav.get_namespace().strip("/")
        route = ROUTES.get(robot)
        if route is None:
            nav.get_logger().warn(f"No route for namespace '{robot}', using the default route.")
            route = ROUTES["default"]
        nav.get_logger().info(f"Patrol node up for '{robot or '(no namespace)'}'")

        wait_for_nav2(nav)
        wait_for_sim_time_and_tf(nav, tf_buffer, base_frame)
        code = patrol(nav, route)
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
