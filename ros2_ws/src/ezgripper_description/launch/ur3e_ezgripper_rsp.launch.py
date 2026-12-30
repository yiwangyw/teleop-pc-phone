"""Adapt the UR driver robot-state-publisher launch to the EZGripper xacro."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    ur_type = LaunchConfiguration("ur_type")
    return LaunchDescription(
        [
            DeclareLaunchArgument("ur_type", default_value="ur3e"),
            DeclareLaunchArgument("robot_ip", default_value="0.0.0.0"),
            DeclareLaunchArgument(
                "kinematics_params_file",
                default_value=PathJoinSubstitution(
                    [
                        FindPackageShare("ur_description"),
                        "config",
                        ur_type,
                        "default_kinematics.yaml",
                    ]
                ),
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    PathJoinSubstitution(
                        [FindPackageShare("ur_robot_driver"), "launch", "ur_rsp.launch.py"]
                    )
                ),
                launch_arguments={
                    "ur_type": ur_type,
                    "robot_ip": LaunchConfiguration("robot_ip"),
                    "kinematics_params_file": LaunchConfiguration(
                        "kinematics_params_file"
                    ),
                    "description_file": PathJoinSubstitution(
                        [
                            FindPackageShare("ezgripper_description"),
                            "urdf",
                            "ur3e_ezgripper.urdf.xacro",
                        ]
                    ),
                }.items(),
            ),
        ]
    )
