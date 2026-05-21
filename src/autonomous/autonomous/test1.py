#!/usr/bin/env python3
"""
Navigate Through Poses — Long-Range Diagonal Navigation
=========================================================
Generates intermediate waypoints between the robot's current pose and a
distant goal, then sends them via Nav2's NavigateThroughPoses action so the
planner only needs to solve short segments (avoiding costmap / planner
timeout issues on long diagonals).

Usage:
    ros2 run nav2_problems main          # with default goal
    # or just: python3 main.py

Adjust GOAL_X, GOAL_Y, GOAL_YAW, and WAYPOINT_SPACING below.
"""

import math
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.duration import Duration
from nav2_msgs.action import NavigateThroughPoses
from geometry_msgs.msg import PoseStamped
import tf2_ros


# ── User-configurable parameters ─────────────────────────────────────────────
GOAL_X = 5.0            # Final goal X in the 'map' frame
GOAL_Y = 0.0            # Final goal Y in the 'map' frame
GOAL_YAW = 0.0           # Final orientation (radians)
WAYPOINT_SPACING = 3.0   # Meters between intermediate waypoints
# ─────────────────────────────────────────────────────────────────────────────


def yaw_to_quaternion(yaw: float):
    """Convert a yaw angle (radians) to a quaternion (x, y, z, w)."""
    return (
        0.0,
        0.0,
        math.sin(yaw / 2.0),
        math.cos(yaw / 2.0),
    )


class NavigateThroughPosesClient(Node):
    def __init__(self):
        super().__init__('navigate_through_poses_client')

        # ── Parameters (override from command line if desired) ───────────
        self.declare_parameter('goal_x', GOAL_X)
        self.declare_parameter('goal_y', GOAL_Y)
        self.declare_parameter('goal_yaw', GOAL_YAW)
        self.declare_parameter('waypoint_spacing', WAYPOINT_SPACING)

        self.goal_x = self.get_parameter('goal_x').value
        self.goal_y = self.get_parameter('goal_y').value
        self.goal_yaw = self.get_parameter('goal_yaw').value
        self.spacing = self.get_parameter('waypoint_spacing').value

        # ── TF listener to get current robot pose ────────────────────────
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        # ── Action client ────────────────────────────────────────────────
        self.action_client = ActionClient(
            self, NavigateThroughPoses, 'navigate_through_poses'
        )

        self.get_logger().info('Waiting for NavigateThroughPoses action server...')
        self.action_client.wait_for_server()
        self.get_logger().info('Action server available!')

        # Give TF a moment to fill
        self._nav_started = False
        self._startup_timer = self.create_timer(2.0, self._start_navigation)

    # ─────────────────────────────────────────────────────────────────────
    def _get_robot_pose(self):
        """Look up the current robot pose (map → base_link)."""
        try:
            t = self.tf_buffer.lookup_transform(
                'map', 'base_link', rclpy.time.Time(),
                timeout=Duration(seconds=5.0),
            )
            return t.transform.translation.x, t.transform.translation.y
        except Exception as e:
            self.get_logger().error(f'TF lookup failed: {e}')
            return None

    # ─────────────────────────────────────────────────────────────────────
    def _generate_waypoints(self, start_x, start_y, goal_x, goal_y):
        """
        Create evenly-spaced waypoints from (start) to (goal).
        The final goal is always included as the last waypoint.
        Intermediate waypoints face towards the next waypoint.
        """
        dx = goal_x - start_x
        dy = goal_y - start_y
        total_dist = math.hypot(dx, dy)

        if total_dist < self.spacing:
            # Close enough — just one waypoint at the goal
            return [self._make_pose(goal_x, goal_y, self.goal_yaw)]

        num_segments = int(math.ceil(total_dist / self.spacing))
        heading = math.atan2(dy, dx)  # bearing toward goal

        waypoints = []
        for i in range(1, num_segments):
            frac = i / num_segments
            wx = start_x + frac * dx
            wy = start_y + frac * dy
            waypoints.append(self._make_pose(wx, wy, heading))

        # Final goal with the user-specified orientation
        waypoints.append(self._make_pose(goal_x, goal_y, self.goal_yaw))
        return waypoints

    # ─────────────────────────────────────────────────────────────────────
    @staticmethod
    def _make_pose(x, y, yaw):
        """Build a PoseStamped in the 'map' frame."""
        pose = PoseStamped()
        pose.header.frame_id = 'map'
        pose.pose.position.x = float(x)
        pose.pose.position.y = float(y)
        pose.pose.position.z = 0.0
        qx, qy, qz, qw = yaw_to_quaternion(yaw)
        pose.pose.orientation.x = qx
        pose.pose.orientation.y = qy
        pose.pose.orientation.z = qz
        pose.pose.orientation.w = qw
        return pose

    # ─────────────────────────────────────────────────────────────────────
    def _start_navigation(self):
        """Called once after TF has had time to populate."""
        # Only run once
        if self._nav_started:
            return
        self._nav_started = True
        self._startup_timer.cancel()

        pose = self._get_robot_pose()
        if pose is None:
            self.get_logger().error('Cannot determine robot pose — aborting.')
            return

        start_x, start_y = pose
        self.get_logger().info(
            f'Robot at ({start_x:.2f}, {start_y:.2f})  →  '
            f'Goal ({self.goal_x:.2f}, {self.goal_y:.2f})'
        )

        waypoints = self._generate_waypoints(
            start_x, start_y, self.goal_x, self.goal_y
        )
        self.get_logger().info(
            f'Generated {len(waypoints)} waypoints '
            f'(spacing ≈ {self.spacing:.1f} m):'
        )
        for i, wp in enumerate(waypoints):
            self.get_logger().info(
                f'  WP {i}: ({wp.pose.position.x:.2f}, '
                f'{wp.pose.position.y:.2f})'
            )

        # ── Send the goal ────────────────────────────────────────────────
        goal_msg = NavigateThroughPoses.Goal()
        goal_msg.poses = waypoints

        self.get_logger().info('Sending NavigateThroughPoses goal...')
        send_future = self.action_client.send_goal_async(
            goal_msg, feedback_callback=self._feedback_cb
        )
        send_future.add_done_callback(self._goal_response_cb)

    # ─────────────────────────────────────────────────────────────────────
    def _goal_response_cb(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().error('Goal was REJECTED by the action server!')
            return
        self.get_logger().info('Goal ACCEPTED — navigating...')
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self._result_cb)

    def _feedback_cb(self, feedback_msg):
        fb = feedback_msg.feedback
        remaining = fb.number_of_poses_remaining
        self.get_logger().info(
            f'Feedback — poses remaining: {remaining}',
            throttle_duration_sec=5.0,
        )

    def _result_cb(self, future):
        result = future.result()
        status = result.status
        if status == 4:  # SUCCEEDED
            self.get_logger().info('🎉 Navigation SUCCEEDED!')
        elif status == 5:  # CANCELED
            self.get_logger().warn('Navigation was CANCELED.')
        elif status == 6:  # ABORTED
            self.get_logger().error('Navigation ABORTED.')
        else:
            self.get_logger().warn(f'Navigation finished with status: {status}')
        rclpy.shutdown()


def main():
    rclpy.init()
    node = NavigateThroughPosesClient()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info('Keyboard interrupt — shutting down.')
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
