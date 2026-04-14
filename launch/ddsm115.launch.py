from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    device_arg = DeclareLaunchArgument(
        'device',
        default_value='/dev/ddsm115',
        description='Serial port device path'
    )

    return LaunchDescription([
        device_arg,
        Node(
            package='ddsm115_driver',
            executable='ddsm115_driver_node',
            name='ddsm115_driver_node',
            output='screen',
            parameters=[
                {'device': LaunchConfiguration('device')}
            ]
        )
    ])
