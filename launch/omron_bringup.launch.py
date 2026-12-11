from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    parameters = {
        name: ParameterValue(LaunchConfiguration(name), value_type=str)
        for name in ("host", "port", "user")
    }

    return LaunchDescription([
        DeclareLaunchArgument("host", default_value="10.10.10.10"),
        DeclareLaunchArgument("port", default_value="7272"),
        DeclareLaunchArgument("user", default_value="steve"),
        Node(
            package="omron_agv",
            executable="omron_laser_node",
            name="lasers",
            parameters=[parameters],
            output="screen",
        ),
        Node(
            package="omron_agv",
            executable="robot_status_node",
            name="status",
            parameters=[parameters],
            output="screen",
        ),
        Node(
            package="omron_agv",
            executable="map_node",
            name="map",
            parameters=[parameters],
            output="screen",
            respawn=True,
            respawn_delay=2.0,
        ),
        Node(
            package="omron_agv",
            executable="speech_node",
            name="speech",
            parameters=[parameters],
            output="screen",
            respawn=True,
            respawn_delay=2.0,
        ),
    ])
