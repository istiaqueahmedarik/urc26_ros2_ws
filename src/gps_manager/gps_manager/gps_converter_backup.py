#!/usr/bin/env python3

import math
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from sensor_msgs.msg import NavSatFix
from std_msgs.msg import Float64

class GpsConverterNode(Node):
    def __init__(self):
        super().__init__('gps_converter_node')

        # Declare parameters
        usa = 0
        if(usa == 1 ):
            self.declare_parameter('start_lat', 23.837701697119773)
            self.declare_parameter('start_lon', 90.35928646267514)
            self.declare_parameter('start_alt', 0.0)
        else:
            self.declare_parameter('start_lat', '/mavros/global_position/global/latitude') 
            self.declare_parameter('start_lon', '/mavros/global_position/global/longitude') 
            self.declare_parameter('start_alt', '/mavros/global_position/global/altitude') 
        
        self.declare_parameter('start_heading', 0.0) # Compass heading in degrees (0=North, 90=East)
        self.declare_parameter('odom_topic', '/Odometry')
        self.declare_parameter('heading_topic', '/mavros/global_position/compass_hdg')
        self.declare_parameter('publish_topic', '/converted_gps')

        # Get parameters
        self.start_lat = self.get_parameter('start_lat').value
        self.start_lon = self.get_parameter('start_lon').value
        self.start_alt = self.get_parameter('start_alt').value
        self.initial_heading = self.get_parameter('start_heading').value
        
        odom_topic = self.get_parameter('odom_topic').value
        heading_topic = self.get_parameter('heading_topic').value
        pub_topic = self.get_parameter('publish_topic').value

        self.heading_received = False
        self.r_earth = 6378137.0 # Earth's radius in meters

        # Subscribers
        self.odom_sub = self.create_subscription(
            Odometry,
            odom_topic,
            self.odom_callback,
            10
        )
        
        from rclpy.qos import QoSProfile, ReliabilityPolicy
        heading_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.heading_sub = self.create_subscription(
            Float64,
            heading_topic,
            self.heading_callback,
            heading_qos
        )

        # Publisher
        self.gps_pub = self.create_publisher(
            NavSatFix,
            pub_topic,
            10
        )

        self.get_logger().info(f"Started GPS Converter Node.")
        self.get_logger().info(f"Subscribing to Odom: {odom_topic}")
        self.get_logger().info(f"Subscribing to Heading: {heading_topic}")
        self.get_logger().info(f"Publishing to: {pub_topic}")
        self.get_logger().info(f"Initial GPS: {self.start_lat}, {self.start_lon}, {self.start_alt}")

    def heading_callback(self, msg):
        if not self.heading_received:
            self.initial_heading = msg.data
            self.heading_received = True
            self.get_logger().info(f"Received initial heading: {self.initial_heading} degrees")

    def odom_callback(self, msg):
        # Local displacements
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y
        z = msg.pose.pose.position.z

        # Convert compass heading to math angle for coordinate transformation
        # If heading = 0 (North), then Forward=North, Left=West
        # North = x*cos(psi) + y*sin(psi)
        # East  = x*sin(psi) - y*cos(psi)
        # where psi is compass heading. Let's verify:
        # If psi = 0: N = x, E = -y (Forward is North, Left is West (negative East))
        # If psi = 90: N = y, E = x (Forward is East, Left is North)
        psi_rad = math.radians(self.initial_heading)
        
        dn = x * math.cos(psi_rad) + y * math.sin(psi_rad)
        de = x * math.sin(psi_rad) - y * math.cos(psi_rad)

        # Convert displacement in meters to decimal degrees
        dLat = (dn / self.r_earth) * (180.0 / math.pi)
        dLon = (de / (self.r_earth * math.cos(math.radians(self.start_lat)))) * (180.0 / math.pi)

        current_lat = self.start_lat + dLat
        current_lon = self.start_lon + dLon
        current_alt = self.start_alt + z

        # Publish the NavSatFix message
        gps_msg = NavSatFix()
        gps_msg.header = msg.header
        gps_msg.latitude = current_lat
        gps_msg.longitude = current_lon
        gps_msg.altitude = current_alt

        # Covariance can be set to all zeros if unknown, or copied from odometry if we want
        # Let's set it to a default unknown / uninitialized state:
        gps_msg.position_covariance_type = NavSatFix.COVARIANCE_TYPE_UNKNOWN

        self.gps_pub.publish(gps_msg)

def main(args=None):
    rclpy.init(args=args)
    node = GpsConverterNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == '__main__':
    main()
