#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
import socket
import math

from geometry_msgs.msg import Twist, Quaternion
from nav_msgs.msg import Odometry

class TeensyWifiOdomNode(Node):
    def __init__(self):
        super().__init__('teensy_wifi_odom_node')

        # --- ROBOT PARAMETERS (CHANGE THESE!) ---
        self.wheel_radius = 0.11  # meters
        self.wheel_base = 0.58    # meters
        self.wheel_circumference = 2 * math.pi * self.wheel_radius
        
        # --- WIFI UDP CONFIGURATION ---
        self.udp_ip = "0.0.0.0"  # Listen on all available WiFi/Ethernet interfaces
        self.udp_port = 8888     # The port Teensy is sending data to

        # Setup UDP Socket
        try:
            self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            self.sock.bind((self.udp_ip, self.udp_port))
            self.sock.settimeout(0.01) # Very short timeout so we don't block ROS
            self.get_logger().info(f"Listening for Teensy WiFi data on UDP Port {self.udp_port}")
        except Exception as e:
            self.get_logger().error(f"Failed to bind UDP socket: {e}")
            raise SystemExit

        # --- PUBLISHERS ---
        self.twist_pub = self.create_publisher(Twist, '/wheel/twist', 10)
        self.odom_pub = self.create_publisher(Odometry, '/wheel/odom', 10)

        # --- ODOMETRY STATE VARIABLES ---
        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0
        self.prev_left_pos = None
        self.prev_right_pos = None

        # Timer to poll the UDP socket at 50Hz (every 0.02 seconds)
        self.timer = self.create_timer(0.02, self.read_wifi_data)

    def read_wifi_data(self):
        try:
            # Read up to 1024 bytes from the socket
            data, addr = self.sock.recvfrom(1024)
            line = data.decode('utf-8').strip()
            
            # Parse [xxx,xxx,xxx,xxx]
            if line.startswith('[') and line.endswith(']'):
                line = line[1:-1] # Remove brackets
                parts = line.split(',')
                
                if len(parts) == 4:
                    left_pos = float(parts[0])
                    left_vel = float(parts[1])
                    right_pos = float(parts[2])
                    right_vel = float(parts[3])
                    
                    self.process_kinematics(left_pos, left_vel, right_pos, right_vel)
                    
        except socket.timeout:
            # This is normal! It just means no new packet arrived in the last 0.01s.
            pass
        except ValueError:
            self.get_logger().warn("Corrupted WiFi data received.")
        except Exception as e:
            self.get_logger().error(f"UDP read error: {e}")

    def process_kinematics(self, left_pos, left_vel, right_pos, right_vel):
        # 1. Calculate Velocities (Twist)
        v_left = left_vel * self.wheel_circumference
        v_right = right_vel * self.wheel_circumference
        
        linear_x = (v_right + v_left) / 2.0
        angular_z = (v_right - v_left) / self.wheel_base

        # 2. Calculate Position (Odometry)
        if self.prev_left_pos is None or self.prev_right_pos is None:
            self.prev_left_pos = left_pos
            self.prev_right_pos = right_pos
            return

        delta_left_pos = (left_pos - self.prev_left_pos) * self.wheel_circumference
        delta_right_pos = (right_pos - self.prev_right_pos) * self.wheel_circumference
        
        self.prev_left_pos = left_pos
        self.prev_right_pos = right_pos

        delta_distance = (delta_right_pos + delta_left_pos) / 2.0
        delta_theta = (delta_right_pos - delta_left_pos) / self.wheel_base

        self.x += delta_distance * math.cos(self.theta + (delta_theta / 2.0))
        self.y += delta_distance * math.sin(self.theta + (delta_theta / 2.0))
        self.theta += delta_theta

        # 3. Publish Data
        current_time = self.get_clock().now().to_msg()
        self.publish_twist(linear_x, angular_z)
        self.publish_odometry(current_time, linear_x, angular_z)

    def publish_twist(self, linear_x, angular_z):
        twist_msg = Twist()
        twist_msg.linear.x = linear_x
        twist_msg.angular.z = angular_z
        self.twist_pub.publish(twist_msg)

    def publish_odometry(self, current_time, linear_x, angular_z):
        odom_msg = Odometry()
        odom_msg.header.stamp = current_time
        odom_msg.header.frame_id = 'odom'
        odom_msg.child_frame_id = 'base_link'

        odom_msg.pose.pose.position.x = self.x
        odom_msg.pose.pose.position.y = self.y
        odom_msg.pose.pose.position.z = 0.0
        
        q = self.get_quaternion_from_euler(0, 0, self.theta)
        odom_msg.pose.pose.orientation = q

        odom_msg.twist.twist.linear.x = linear_x
        odom_msg.twist.twist.angular.z = angular_z

        self.odom_pub.publish(odom_msg)

    def get_quaternion_from_euler(self, roll, pitch, yaw):
        qx = math.sin(roll/2) * math.cos(pitch/2) * math.cos(yaw/2) - math.cos(roll/2) * math.sin(pitch/2) * math.sin(yaw/2)
        qy = math.cos(roll/2) * math.sin(pitch/2) * math.cos(yaw/2) + math.sin(roll/2) * math.cos(pitch/2) * math.sin(yaw/2)
        qz = math.cos(roll/2) * math.cos(pitch/2) * math.sin(yaw/2) - math.sin(roll/2) * math.sin(pitch/2) * math.cos(yaw/2)
        qw = math.cos(roll/2) * math.cos(pitch/2) * math.cos(yaw/2) + math.sin(roll/2) * math.sin(pitch/2) * math.sin(yaw/2)
        return Quaternion(x=qx, y=qy, z=qz, w=qw)

def main(args=None):
    rclpy.init(args=args)
    node = TeensyWifiOdomNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.sock.close()
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
