#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
import time

class ZedGnssCalibrator(Node):
    def __init__(self):
        super().__init__('zed_gnss_calibrator')

        self.publisher_ = self.create_publisher(Twist, '/cmd_vel', 10)

        self.start_time = time.time()
        self.total_duration = 120.0  # seconds

        self.timer = self.create_timer(0.1, self.timer_callback)  # 10 Hz

        # Define cycle timing
        self.cycle_duration = 7.0  # total cycle time

        self.get_logger().info("Starting patterned ZED-GNSS calibration motion...")

    def timer_callback(self):
        elapsed_total = time.time() - self.start_time

        msg = Twist()

        if elapsed_total >= self.total_duration:
            # Stop robot
            msg.linear.x = 0.0
            msg.angular.z = 0.0
            self.publisher_.publish(msg)
            self.get_logger().info("Calibration motion complete.")
            rclpy.shutdown()
            return

        # Time inside current cycle
        t = elapsed_total % self.cycle_duration

        # Motion phases
        if t < 3.0:
            # Forward
            msg.linear.x = 0.2
            msg.angular.z = 0.0

        elif t < 3.5:
            # Turn in place
            msg.linear.x = 0.0
            msg.angular.z = 0.3

        elif t < 4.0:
            # Backward + turn
            msg.linear.x = -0.15
            msg.angular.z = -0.3

        else:
            # Backward straight
            msg.linear.x = -0.2
            msg.angular.z = 0.0

        self.publisher_.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = ZedGnssCalibrator()
    rclpy.spin(node)


if __name__ == '__main__':
    main()
