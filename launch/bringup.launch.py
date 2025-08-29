from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    port = LaunchConfiguration('port')
    baud = LaunchConfiguration('baud')

    return LaunchDescription([
        DeclareLaunchArgument('port', default_value='/dev/ttyACM0'),
        DeclareLaunchArgument('baud', default_value='1000000'),
        Node(
            package='tb3_arduino_driver',
            executable='driver',
            name='tb3_arduino_driver',
            output='screen',
            parameters=[{
                'port': port,
                'baud': baud,
            }, ('config/driver.yaml')],
        )
    ])

