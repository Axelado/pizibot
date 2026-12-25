import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('pizibot_hardware')
    display_params = os.path.join(pkg_share, 'param', 'lcd.yaml')
    status_params = os.path.join(pkg_share, 'param', 'robot_status.yaml')

    return LaunchDescription([
        Node(
            package='pizibot_hardware',
            executable='lcd_display_node',
            name='lcd_display_node',
            output='screen',
            parameters=[display_params],
        ),
        Node(
            package='pizibot_hardware',
            executable='robot_status_node',
            name='robot_status_node',
            output='screen',
            parameters=[status_params],
        ),
    ])
