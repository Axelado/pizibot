from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, TimerAction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    motor = Node(
        package='pizibot_hardware',
        executable='lidar_motor_node.py',
        name='lidar_motor',
        output='screen',
    )

    # RPLidar A1M8 sur l'UART0 de la Pi (GPIO14/15)
    driver = Node(
        name='rplidar_composition',
        package='rplidar_ros',
        executable='rplidar_composition',
        output='screen',
        parameters=[{
            'serial_port': LaunchConfiguration('lidar_port'),
            'serial_baudrate': 115200,  # A1 / A2
            'frame_id': 'laser_frame',
            'inverted': False,
            'angle_compensate': True,
            'flip_x_axis': False,
            'scan_mode': 'Standard',
        }],
    )

    return LaunchDescription([
        DeclareLaunchArgument('lidar_port', default_value='/dev/ttyAMA0'),
        motor,
        # Laisse le moteur prendre sa vitesse avant de demander un scan
        TimerAction(period=3.0, actions=[driver]),
    ])
