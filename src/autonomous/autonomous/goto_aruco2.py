#!/usr/bin/env python3

import rclpy
import threading
import time
from goto_goal2 import GoToGoalNode
from detect_aruco2 import ArucoDetector
from rclpy.executors import MultiThreadedExecutor
import math
import numpy as np


class PentaGon:
    def __init__(self, radius=10, h=0, k=0, theta=0):
        self.radius = radius
        self.angle = (math.pi*2)/5

        self.trans_matrix = np.array(
            [
                [math.cos(theta), -math.sin(theta), h],
                [math.sin(theta),  math.cos(theta), k],
                [0,                0,               1]
            ])

    def generate_points(self):
        points = []

        angle = self.angle
        for i in range(5):
            angle = self.angle*i

            x = self.radius*math.cos(angle)
            y = self.radius*math.sin(angle)

            p = np.array([x, y, 1])
            p = self.trans_matrix @ p
            
            points.append((float(p[0]), float(p[1])))
        

        return points
    

def get_manual_goal(rover_driver):
    """
    Prompts the user for X and Y coordinates in the terminal.
    """
    try:
        user_input = input("\nEnter goal as 'x, y' (or 'q' to quit manual mode): ")
        if user_input.lower() == 'q':
            return False
            
        # Split the string and convert to floats
        x, y = map(float, user_input.split(','))
        
        print(f"Sending robot to: X={x}, Y={y}")
        rover_driver.send_goal(x, y)
        return True
    except ValueError:
        print("Invalid input. Please enter numbers in the format: 1.5, 2.0")
        return True


def main():
    print("DEBUG: Script started")
    rclpy.init()
    
    detector = ArucoDetector()
    rover_driver = GoToGoalNode()
    pentagon = PentaGon(radius=10, h=0, k=0)
    points = pentagon.generate_points()
    

    executor = MultiThreadedExecutor()
    executor.add_node(detector)
    executor.add_node(rover_driver)

    thread = threading.Thread(target=executor.spin, daemon=True)
    thread.start()
    
    print("DEBUG: Script has started, press Ctrl+C to stop")

    marker_visited = 0
    try:

        print("DEBUG: Phase 1: spin to detect aruco")
        rover_driver.spin(math.pi*2)

        time.sleep(2)  # wait for the server to accept the goal and start spinning

        while rover_driver._spin_goal_handle is not None:
            if detector.detections:
                print(f"DEBUG: Detected ArUco markers: {detector.detections}")
                
                print("DEBUG: Phase 2: approaching the marker")
                target = detector.detections[0]
                x,y,z = target['position']
                rover_driver.send_goal(x-0.2,y)

                #waiting for the robot to reach the goal
                while rover_driver._nav_goal_handle is not None:
                    time.sleep(0.1)
                
                marker_visited += 1
                break

            time.sleep(0.1)

        print("DEBUG: Phase 3: Pentagon Search")



    except KeyboardInterrupt:
        print("DEBUG: KeyboardInterrupt received, shutting down...")
    finally:
        rclpy.shutdown()
        thread.join()


if __name__ == '__main__':
    main()
