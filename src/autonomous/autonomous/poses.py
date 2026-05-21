#!/usr/bin/env python3

import math
import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from tf_transformations import quaternion_from_euler

def create_pose(navigator, x, y, yaw, frame_id='map'):
    """Helper function to create a PoseStamped message."""
    pose = PoseStamped()
    pose.header.frame_id = frame_id
    pose.header.stamp = navigator.get_clock().now().to_msg()
    pose.pose.position.x = float(x)
    pose.pose.position.y = float(y)
    
    q = quaternion_from_euler(0.0, 0.0, yaw)
    pose.pose.orientation.x = q[0]
    pose.pose.orientation.y = q[1]
    pose.pose.orientation.z = q[2]
    pose.pose.orientation.w = q[3]
    return pose

def main():
    rclpy.init()
    navigator = BasicNavigator()

    print("Waiting for Nav2...")
    navigator.waitUntilNav2Active()

    # 1. User Input
    try:
        print("\n--- Long Range Mission Planner ---")
        goal_x = float(input("Enter Target X: "))
        goal_y = float(input("Enter Target Y: "))
    except ValueError:
        print("Invalid input.")
        return

    # 2. Calculate segments
    # Based on your 50x50m rolling window, we use 15m intervals
    interval = 15.0  
    distance = math.hypot(goal_x, goal_y)
    angle = math.atan2(goal_y, goal_x)
    num_steps = int(distance // interval)

    route_poses = []

    # Add intermediate waypoints
    for i in range(1, num_steps + 1):
        curr_dist = i * interval
        x = curr_dist * math.cos(angle)
        y = curr_dist * math.sin(angle)
        route_poses.append(create_pose(navigator, x, y, angle))

    # Add the final exact goal
    route_poses.append(create_pose(navigator, goal_x, goal_y, angle))

    print(f"Generated {len(route_poses)} waypoints for a {distance:.2f}m trip.")

    # 3. Start Mission
    navigator.goThroughPoses(route_poses)

    # 4. Monitor Progress
    i = 0
    while not navigator.isTaskComplete():
        feedback = navigator.getFeedback()
        if feedback and i % 5 == 0:
            print(f'Distance remaining: {feedback.distance_remaining:.2f} meters.')
        i += 1
        rclpy.spin_once(navigator, timeout_sec=1.0)

    # 5. Final Result
    result = navigator.getResult()
    if result == TaskResult.SUCCEEDED:
        print('Mission succeeded!')
    elif result == TaskResult.CANCELED:
        print('Mission was canceled.')
    elif result == TaskResult.FAILED:
        print('Mission failed!')

    rclpy.shutdown()

if __name__ == '__main__':
    main()
