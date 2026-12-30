"""Publish a saved easy_handeye2 eye-on-base calibration."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    calibration_name = LaunchConfiguration("calibration_name")
    publisher = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [FindPackageShare("easy_handeye2"), "launch", "publish.launch.py"]
            )
        ),
        launch_arguments={"name": calibration_name}.items(),
    )
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "calibration_name", default_value="ur3e_external_video2"
            ),
            publisher,
        ]
    )
