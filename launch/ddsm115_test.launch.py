from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    device_arg = DeclareLaunchArgument(
        'device',
        default_value='/dev/ddsm115',
        description='Serial port device path'
    )

    # Include the main ddsm115 driver launch
    driver_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('ddsm115_driver'),
                'launch',
                'ddsm115.launch.py'
            ])
        ),
        launch_arguments={'device': LaunchConfiguration('device')}.items()
    )

    # Delay the test node slightly to let the driver start up
    cmd_test_node = TimerAction(
        period=2.0,
        actions=[
            Node(
                package='ddsm115_driver',
                executable='cmd_test.py',
                name='cmd_test_node',
                output='screen',
            )
        ]
    )

    return LaunchDescription([
        device_arg,
        driver_launch,
        cmd_test_node,
    ])
