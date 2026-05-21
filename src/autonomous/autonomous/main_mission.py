#!/usr/bin/env python3

import rclpy
from rclpy.executors import MultiThreadedExecutor
from geometry_msgs.msg import PoseStamped
import threading
import time
import math
import numpy as np
from std_msgs.msg import String
from rclpy.qos import QoSProfile

from detect_aruco2 import ArucoDetector
from goto_goal3 import GotoGoalNode


class PentaGon:
    def __init__(self, radius=2.0, h=0, k=0):
        self.radius = radius
        # 5 points
        self.angle = (math.pi*2)/5
        self.h = h
        self.k = k

    def generate_points(self):
        points = []
        for i in range(5):
            theta = self.angle * i
            # Standard circle formula
            x = self.h + self.radius * math.cos(theta)
            y = self.k + self.radius * math.sin(theta)
            points.append((x, y))
        return points

class MissionController:
    def __init__(self, nav_node, vision_node):
        self.nav = nav_node
        self.vision = vision_node

        self.mission_status = "r" #green for autonomous, #r# for mission complete
        self.mission_status_publisher = self.nav.create_publisher(String, '/color_topic', 10)

        self.status_timer = self.nav.create_timer(5.0, self._publish_status)

        self.found_ids = set()
        self.target_count = 2

    
    def _publish_status(self):
        msg = String()
        msg.data = self.mission_status
        self.mission_status_publisher.publish(msg)


    def approach_tag(self, tag_data):
        tag_id = tag_data['id']
        if tag_id in self.found_ids:
            return
        
        self.nav.get_logger().info(f"!!! FOUND TAG {tag_id} !!! Approaching...")

        #tag position
        x = tag_data['position'][0]
        y = tag_data['position'][1]

        #go to tag
        self.nav.go_to_pose(x - 1, y-0.5, "base_link") #approach a bit from the side

        self.found_ids.add(tag_id)
        self.nav.get_logger().info(f"Tag {tag_id} reacheded successfully!")
        time.sleep(1)
    
    def spin_and_look(self):
        """
            spins and if found goes towards it
        """

        for i in range(10):
            if len(self.found_ids) >= self.target_count:
                return

            self.nav.spin_step(speed=0.5, move_time=0.1, stop_time=1.0)

            if self.vision.detections:
                tag = self.vision.detections[0]
                if tag['id'] not in self.found_ids:
                    self.approach_tag(tag)
                    return

    def run(self):
        time.sleep(3.0) #wating for ROS and other dependencies to start


        #search points, (0,0) + 5 pentagon points
        search_points = []

        penta = PentaGon(radius=10.0, h=0, k=0)
        search_points += penta.generate_points()


        for i, (x,y) in enumerate(search_points):
            if len(self.found_ids) >= self.target_count:
                break
            
            self.nav.get_logger().info(f"Moving to Search Point {i+1}: ({x:.2f}, {y:.2f})")

            # 'odom' frame means "Relative to where I started"
            success = self.nav.go_to_pose(x, y, frame_id='odom')

            if success:
                self.spin_and_look()
        
        self.mission_status = "b" #red for mission complete

        self.nav.get_logger().info(f"Mission Done. Found {len(self.found_ids)} tags.")
        self.nav.stop_robot()
        rclpy.shutdown()


def main():
    rclpy.init()
    nav = GotoGoalNode()
    vis = ArucoDetector()
    mission = MissionController(nav, vis)

    executor = MultiThreadedExecutor()
    executor.add_node(nav)
    executor.add_node(vis)

    t = threading.Thread(target=mission.run, daemon=True)
    t.start()

    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        nav.destroy_node()
        vis.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
