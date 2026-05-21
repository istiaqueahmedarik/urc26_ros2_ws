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
            qos_profile_sensor_data
        )

        #initialization
        print('Waiting for Nav2 action server...')
        self._nav_client.wait_for_server()
        print('Nav2 action server is ready!')



def main():
    rclpy.init()
    node = GotoGoalNode()

    

    if node._nav_success:
        print('Navigation succeeded!')
    else:
        print('Navigation failed or was canceled.')

    rclpy.shutdown()

if __name__ == '__main__':
    main()