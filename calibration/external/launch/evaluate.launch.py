"""Open easy_handeye2's evaluator for the saved external-camera calibration."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    calibration_name = LaunchConfiguration("calibration_name")
    evaluator = Node(
        package="easy_handeye2",
        executable="rqt_evaluator.py",
        # Use the same Ubuntu Python / Qt5 pairing as the calibrator.
        prefix="/usr/bin/python3",
        name="handeye_rqt_evaluator",
        output="screen",
        parameters=[{"name": calibration_name}],
    )
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "calibration_name", default_value="ur3e_external_video2"
            ),
            evaluator,
        ]
    )
