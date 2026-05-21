#!/usr/bin/env python3

import math
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.qos import qos_profile_sensor_data

from nav2_msgs.action import NavigateToPose, Spin
from nav2_msgs.msg import Odometry

class GoToGoalNode(Node):

    def __init__(self):
        super().__init__('go_to_goal_node')

        # Action clients
        self._nav_client = ActionClient(
            self, NavigateToPose, 'navigate_to_pose'
        )
        self._spin_client = ActionClient(
            self, Spin, 'spin'
        )

        # Goal handles
        self._nav_goal_handle = None
        self._spin_goal_handle = None

        #State tracking
        self.current_x = 0.0
        self.current_y = 0.0
        self.current_yaw = 0.0
        self.position_received = False

        self.get_logger().info('Waiting for Nav2 action servers...')
        self._nav_client.wait_for_server()
        self._spin_client.wait_for_server()
        self.get_logger().info('Nav2 action servers are ready!')
    
    # ==================================================
    # ACTION HELPERS
    # ==================================================
    def is_busy(self):
        return self._nav_goal_handle is not None or self._spin_goal_handle is not None

    # ==================================================
    # NAVIGATION
    # ==================================================

    def send_goal(self, x: float, y: float):
        goal_msg = NavigateToPose.Goal()

        goal_msg.pose.header.frame_id = 'map'
        goal_msg.pose.header.stamp = self.get_clock().now().to_msg()

        goal_msg.pose.pose.position.x = x
        goal_msg.pose.pose.position.y = y
        goal_msg.pose.pose.position.z = 0.0

        # No rotation
        goal_msg.pose.pose.orientation.w = 1.0

        self.get_logger().info(f'Navigating to x={x}, y={y}')

        future = self._nav_client.send_goal_async(
            goal_msg,
            feedback_callback=self.nav_feedback_callback
        )
        future.add_done_callback(self.nav_goal_response_callback)

    def nav_goal_response_callback(self, future):
        goal_handle = future.result()

        if not goal_handle.accepted:
            self.get_logger().error('Navigation goal rejected')
            return

        self.get_logger().info('Navigation goal accepted')
        self._nav_goal_handle = goal_handle

        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self.nav_result_callback)

    def nav_result_callback(self, future):
        status = future.result().status

        if status == 4:
            self.get_logger().info('Navigation succeeded!')
        elif status == 5:
            self.get_logger().warn('Navigation canceled')
        elif status == 6:
            self.get_logger().error('Navigation aborted')
        else:
            self.get_logger().info(f'Navigation finished with status {status}')

        self._nav_goal_handle = None

    def nav_feedback_callback(self, feedback_msg):
        pos = feedback_msg.feedback.current_pose.pose.position
        self.get_logger().info(
            f'Current position: x={pos.x:.2f}, y={pos.y:.2f}',
            throttle_duration_sec=2.0
        )

    def stop_navigation(self):
        if self._nav_goal_handle is not None:
            self.get_logger().info('Canceling navigation goal...')
            self._nav_goal_handle.cancel_goal_async()
        else:
            self.get_logger().info('No active navigation goal to stop.')

    # ==================================================
    # SPIN
    # ==================================================

    def spin(self, angle_rad: float, time_allowance_sec: float = 10.0):
        """
        Spin the rover in place using Nav2 Spin server.
        + angle_rad = CCW
        - angle_rad = CW
        """

        # goal_msg = Spin.Goal()
        # goal_msg.target_yaw = angle_rad
        # goal_msg.time_allowance = Duration(
        #     seconds=time_allowance_sec
        # ).to_msg()

        # self.get_logger().info(
        #     f'Spinning {math.degrees(angle_rad):.1f} degrees'
        # )

        # future = self._spin_client.send_goal_async(goal_msg)
        # future.add_done_callback(self.spin_goal_response_callback)

        goal_msg = Spin.Goal()
        goal_msg.target_yaw = angle_rad
        goal_msg.time_allowance = Duration(seconds=time_allowance_sec).to_msg()

        print("DEBUG: SPINING, from spin method")

        future = self._spin_client.send_goal_async(goal_msg)
        future.add_done_callback(self.spin_goal_response_callback)

    def spin_goal_response_callback(self, future):
        goal_handle = future.result()

        if not goal_handle.accepted:
            self.get_logger().error('Spin goal rejected')
            self._spin_goal_handle = None
            return

        self.get_logger().info('Spin goal accepted')
        self._spin_goal_handle = goal_handle

        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self.spin_result_callback)

    def spin_result_callback(self, future):
        status = future.result().status

        if status == 4:
            self.get_logger().info('Spin completed successfully!')
        elif status == 5:
            self.get_logger().warn('Spin canceled')
        elif status == 6:
            self.get_logger().error('Spin aborted')
        else:
            self.get_logger().info(f'Spin finished with status {status}')

        self._spin_goal_handle = None

    def stop_spin(self):
        """
        Cancel the active spin action.
        """
        if self._spin_goal_handle is not None:
            self.get_logger().info('Stopping spin...')
            self._spin_goal_handle.cancel_goal_async()
        else:
            self.get_logger().info('No active spin to stop.')

    # ==================================================
    # SHUTDOWN SAFETY
    # ==================================================

    def stop_all(self):
        self.stop_navigation()
        self.stop_spin()


# ==================================================
# MAIN
# ==================================================

def main(args=None):
    rclpy.init(args=args)

    node = GoToGoalNode()

    # -------- EXAMPLES --------
    # node.send_goal(1.0, 2.0)
    # node.spin(math.pi)        # 180° CCW
    # node.stop_spin()
    # -------------------------

    rclpy.spin(node)

    node.stop_all()
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '_main_':
    main()