import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    port_arg = DeclareLaunchArgument(
        'port',
        default_value='/dev/ttyUSB0',
        description='Serial port for ESP8266MOD microcontroller',
    )
    use_serial_arg = DeclareLaunchArgument(
        'use_serial',
        default_value='true',
        description='Whether to launch the ESP8266 serial_bridge node',
    )

    arm_gazebo_share = get_package_share_directory('arm_gazebo')
    sim_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(arm_gazebo_share, 'launch', 'sim.launch.py')
        )
    )

    serial_bridge_node = Node(
        package='arm_control',
        executable='serial_bridge',
        name='serial_bridge',
        output='screen',
        parameters=[{'port': LaunchConfiguration('port'), 'baudrate': 115200}],
        condition=IfCondition(LaunchConfiguration('use_serial')),
    )

    action_server_node = Node(
        package='arm_control',
        executable='pick_and_place_server',
        name='pick_and_place_server',
        output='screen',
    )

    return LaunchDescription([
        port_arg,
        use_serial_arg,
        sim_launch,
        serial_bridge_node,
        action_server_node,
    ])
