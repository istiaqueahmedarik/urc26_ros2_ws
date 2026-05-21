import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration

def generate_launch_description():
    pkg_dir = get_package_share_directory('gps_manager')
    default_config = os.path.join(pkg_dir, 'config', 'gps_manager.yaml')

    params_file_arg = DeclareLaunchArgument(
        'params_file',
        default_value=default_config,
        description='Full path to the ROS2 parameters file to use'
    )

    node = Node(
        package='gps_manager',
        executable='gps_converter_node',
        name='gps_converter_node',
        parameters=[LaunchConfiguration('params_file')],
        output='screen'
    )

    return LaunchDescription([
        params_file_arg,
        node
    ])
