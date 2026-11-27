import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('camsense_x1_ros2')
    params = os.path.join(share, 'config', 'camsense_x1.yaml')
    port = LaunchConfiguration('port')
    return LaunchDescription([
        DeclareLaunchArgument('port', default_value='/dev/ttyUSB0'),
        Node(
            package='camsense_x1_ros2',
            executable='camsense_x1_node',
            name='camsense_x1',
            parameters=[params, {'port': port}],
            output='screen',
        ),
    ])
