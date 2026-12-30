from pathlib import Path

from ezgripper_description.launch_guard import after_valid_tcp
from ezgripper_description.paths import project_root

import yaml
from ament_index_python.packages import get_package_share_directory
from ezgripper_description.moveit_config import build_moveit_config
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def _load_yaml(path: Path):
    with path.open(encoding="utf-8") as stream:
        return yaml.safe_load(stream)


def generate_launch_description() -> LaunchDescription:
    package_share = Path(get_package_share_directory("android_moba_teleop"))
    multiview_share = Path(get_package_share_directory("multiview_teleop"))
    config_file = LaunchConfiguration("config_file")
    start_moveit = LaunchConfiguration("start_moveit")
    start_servo = LaunchConfiguration("start_servo")
    ur_type = LaunchConfiguration("ur_type")
    launch_rviz = LaunchConfiguration("launch_rviz")
    kinematics_params_file = LaunchConfiguration("kinematics_params_file")
    tcp_params_file = LaunchConfiguration("tcp_params_file")

    moveit_config = build_moveit_config(
        ur_type=ur_type,
        kinematics_params=kinematics_params_file,
        tcp_params_file=tcp_params_file,
    )
    servo_params = {
        "moveit_servo": _load_yaml(multiview_share / "config" / "ur3e_servo.yaml")
    }
    moveit = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [FindPackageShare("ezgripper_description"), "launch", "ezgripper_moveit.launch.py"]
            )
        ),
        condition=IfCondition(start_moveit),
        launch_arguments={
            "ur_type": ur_type,
            "launch_rviz": launch_rviz,
            "kinematics_params_file": kinematics_params_file,
            "tcp_params_file": tcp_params_file,
        }.items(),
    )
    wait_for_tcp = Node(
        package="ezgripper_description", executable="wait_for_valid_tcp", output="screen"
    )
    servo = Node(
        package="moveit_servo",
        executable="servo_node",
        name="servo_node",
        condition=IfCondition(start_servo),
        parameters=[moveit_config.to_dict(), servo_params, {"use_sim_time": False}],
        output="screen",
    )
    gateway = Node(
        package="android_moba_teleop",
        executable="android_moba_teleop",
        arguments=["--config", config_file],
        output="screen",
        emulate_tty=True,
    )
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "config_file",
                default_value=str(package_share / "config" / "android_moba_teleop.yaml"),
            ),
            DeclareLaunchArgument("start_moveit", default_value="true"),
            DeclareLaunchArgument("start_servo", default_value="true"),
            DeclareLaunchArgument("ur_type", default_value="ur3e"),
            DeclareLaunchArgument("launch_rviz", default_value="false"),
            DeclareLaunchArgument(
                "kinematics_params_file",
                default_value=str(project_root() / ".ur_calibration/ur3e.yaml"),
            ),
            DeclareLaunchArgument(
                "tcp_params_file",
                default_value=str(
                    Path(get_package_share_directory("ezgripper_description"))
                    / "config"
                    / "ezgripper_tcp_v1.yaml"
                ),
            ),
            moveit,
            wait_for_tcp,
            RegisterEventHandler(
                OnProcessExit(target_action=wait_for_tcp, on_exit=after_valid_tcp(servo, gateway))
            ),
        ]
    )
