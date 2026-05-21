#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.duration import Duration
from geometry_msgs.msg import Twist
from nav2_msgs.action import NavigateToPose
from action_msgs.msg import GoalStatus
from rclpy.qos import qos_profile_sensor_data

import threading
import time


class GotoGoalNode(Node):
    def __init__(self):
        super().__init__('goto_goal_node')

        #navigation action client
        self._nav_client = ActionClient(
            self,
            NavigateToPose,
            'navigate_to_pose'
        )

        # internal state for blocking behavior
        self._nav_done_event = threading.Event()
        self._nav_success = False

        #creating publisher for cmd_vel to spin
        self.cmd_vel_pub = self.create_publisher(
            Twist,
            'cmd_vel',
            10
        )

        #initialization
        print('Waiting for Nav2 action server...')
        self._nav_client.wait_for_server()
        print('Nav2 action server is ready!')

    def go_to_pose(self, x: float, y: float, frame_id='base_link'):
        """
        Sends a goal to Nav2 and BLOCKS until the robot gets there (or fails).
        This is designed to be called from a separate 'mission' thread.
        """
        goal_msg = NavigateToPose.Goal()
        goal_msg.pose.header.frame_id = frame_id
        goal_msg.pose.header.stamp = self.get_clock().now().to_msg()

        #setting position
        goal_msg.pose.pose.position.x = x
        goal_msg.pose.pose.position.y = y
        goal_msg.pose.pose.orientation.w = 1.0 #does not care about the final heading
        print(f'Navigating to x={x:.2f}, y={y:.2f}...')


        # Reset the event flag
        self._nav_done_event.clear()
        self._nav_success = False


        # Send the goal
        send_goal_future = self._nav_client.send_goal_async(
            goal_msg,
            feedback_callback=self._nav_feedback_callback
        )
        send_goal_future.add_done_callback(self._goal_response_callback)

        # WAIT HERE until the callbacks trigger the event
        self._nav_done_event.wait()
        
        return self._nav_success

 # --- Internal Callbacks for Nav2 ---
    def _goal_response_callback(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().error('Goal rejected')
            self._nav_done_event.set()
            return

        self._goal_handle = goal_handle
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self._get_result_callback)

    def _get_result_callback(self, future):
        status = future.result().status
        if status == GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().info('Goal Reached!')
            self._nav_success = True
        else:
            self.get_logger().warn(f'Navigation failed with status: {status}')
            self._nav_success = False
        
        # Signal the main thread that we are done
        self._nav_done_event.set()

    def _nav_feedback_callback(self, feedback_msg):
        print(f'Nav Feedback: {feedback_msg.feedback.current_pose.pose.position.x:.2f}, {feedback_msg.feedback.current_pose.pose.position.y:.2f}')


    def spin_step(self, speed=0.5, move_time=0.5, stop_time=2.0):
        """
        1. Spins for 'move_time' seconds.
        2. Stops.
        3. Waits for 'stop_time' seconds (for camera to stabilize).
        """

        self.get_logger().info('Performing Spin Step...')

        #start spin
        twist = Twist()
        twist.angular.z = float(speed)
        self.cmd_vel_pub.publish(twist)

        #move
        time.sleep(move_time)

        #Stop
        twist.angular.z = 0.0
        self.cmd_vel_pub.publish(twist)

        self.get_logger().info(f'Stopped. Waiting {stop_time}s for camera...')
        time.sleep(stop_time)
    
    def stop_robot(self):
        twist = Twist()
        self.cmd_vel_pub.publish(twist)




def main():
    rclpy.init()
    node = GotoGoalNode()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
