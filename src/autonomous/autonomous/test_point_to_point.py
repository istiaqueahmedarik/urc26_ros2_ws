import rclpy
import threading
import time
import math
from goto_goal2 import GoToGoalNode
from detect_aruco2 import ArucoDetector
from rclpy.executors import MultiThreadedExecutor

def point_to_point_test():
    print("DEBUG: Starting Point-to-Point Test...")
    rclpy.init()
    
    detector = ArucoDetector()
    rover_driver = GoToGoalNode()

    # Executor handles the background data (Images + Nav2 feedback)
    executor = MultiThreadedExecutor()
    executor.add_node(detector)
    executor.add_node(rover_driver)

    thread = threading.Thread(target=executor.spin, daemon=True)
    thread.start()
    
    print("\n--- TEST MODE ACTIVE ---")
    print("Commands: 'x, y' (e.g. 1.0, 0.5) or 'q' to quit")

    try:
        while rclpy.ok():
            # 1. Get User Input
            user_input = input("\nEnter Target (x, y): ")
            
            if user_input.lower() == 'q':
                print("Exiting test...")
                break
            
            try:
                x, y = map(float, user_input.split(','))
            except ValueError:
                print("Invalid format! Use: x, y")
                continue

            # 2. Send the Goal
            rover_driver.send_goal(x, y)
            print(f"Robot dispatched to ({x}, {y}). Waiting for arrival...")

            # 3. Wait Loop (Crucial: This keeps the script from killing the goal)
            # We wait while a goal handle exists
            while rclpy.ok():
                # If the goal handle becomes None, the result_callback has finished
                if rover_driver._nav_goal_handle is None:
                    # Small delay to ensure the log prints from the callback
                    time.sleep(0.5) 
                    break
                
                # While moving, show if we see any ArUco markers
                if detector.detections:
                    marker = detector.detections[0]
                    print(f"  [Camera] I see Marker ID {marker['id']} at {marker['position'][0]:.2f}m", end='\r')
                
                time.sleep(0.2)
            
            print("\nReady for next command.")

    except KeyboardInterrupt:
        print("\nInterrupted by user.")
    finally:
        rover_driver.stop_all()
        rclpy.shutdown()
        print("ROS 2 Shutdown complete.")

if __name__ == '__main__':
    point_to_point_test()