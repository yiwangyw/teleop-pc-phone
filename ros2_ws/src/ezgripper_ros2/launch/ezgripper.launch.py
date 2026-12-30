from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    default_config = PathJoinSubstitution(
        [FindPackageShare("ezgripper_ros2"), "config", "ezgripper.yaml"]
    )
    config_file = LaunchConfiguration("config_file")
    port = LaunchConfiguration("port")
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "config_file",
                default_value=default_config,
                description="EZGripper ROS parameter YAML file.",
            ),
            DeclareLaunchArgument(
                "port",
                default_value="/dev/ttyUSB0",
                description="USB-to-RS485 serial device on the ROS PC.",
            ),
            Node(
                package="ezgripper_ros2",
                executable="ezgripper_node",
                name="ezgripper",
                output="screen",
                emulate_tty=True,
                parameters=[config_file, {"port": port}],
            ),
        ]
    )
