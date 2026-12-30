from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    package_share = Path(get_package_share_directory("android_moba_teleop"))
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "tracker_config",
                default_value=str(package_share / "config" / "phone_calibration.yaml"),
            ),
            Node(
                package="android_moba_teleop",
                executable="phone_apriltag_tracker",
                name="phone_apriltag_tracker",
                parameters=[
                    LaunchConfiguration("tracker_config"),
                    {"capture_only": True},
                ],
                output="screen",
            ),
        ]
    )
