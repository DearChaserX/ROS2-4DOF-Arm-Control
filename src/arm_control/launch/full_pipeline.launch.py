import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    gazebo_share = get_package_share_directory('arm_gazebo')

    port_arg = DeclareLaunchArgument(
        'port',
        default_value='/dev/ttyUSB0',
        description='Serial port connected to the ESP8266MOD',
    )

    sim_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(gazebo_share, 'launch', 'sim.launch.py')
        )
    )

    serial_bridge = Node(
        package='arm_control',
        executable='serial_bridge',
        output='screen',
        parameters=[{
            'port': LaunchConfiguration('port'),
            'baudrate': 115200,
        }],
    )

    slider_gui = Node(
        package='arm_control',
        executable='slider_gui',
        output='screen',
    )

    return LaunchDescription([
        port_arg,
        sim_launch,
        serial_bridge,
        slider_gui,
    ])
