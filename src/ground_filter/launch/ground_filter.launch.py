from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='ground_filter',
            executable='ground_filter_node',
            name='ground_filter_node',
            output='screen',
            parameters=[{
                'input_topic':   '/cloud_registered_body',
                'output_topic':  '/cloud_filtered',
                'lidar_x': 0.3,   # LiDAR position in base_link
                'lidar_y': 0.0,
                'lidar_z': 0.6,
                'angle_min_deg': 0.0,  # ignore rays shallower than 15° down
                'angle_max_deg': 90.0,  # ignore rays steeper than 52° down (pure ground)
            }]
        )
    ])
