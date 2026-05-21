ros2 launch zed_wrapper zed_camera.launch.py camera_model:=zed2i
ros2 run tf2_ros static_transform_publisher 0 0 0 0 0 0 zed_camera_link base_link
ros2 launch nav2_bringup navigation_launch.py params_file:=/home/orin/ros2_ws/src/autonomous/config/nav2_params.yaml use_sim_time:=false
python goto_goal.py
