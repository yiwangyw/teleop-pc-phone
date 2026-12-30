import math
from pathlib import Path

from ezgripper_description.launch_guard import after_valid_tcp
from ezgripper_description.paths import project_root

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
    RegisterEventHandler,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from ezgripper_description.moveit_config import build_moveit_config


def _load_yaml(path: Path):
    with path.open(encoding="utf-8") as stream:
        return yaml.safe_load(stream)


def _start_servo(context, *, moveit_config):
    profile_path = Path(LaunchConfiguration("servo_params_file").perform(context))
    profile = _load_yaml(profile_path)
    if not isinstance(profile, dict):
        raise ValueError(f"Servo profile must be a YAML mapping: {profile_path}")
    lower = float(profile["lower_singularity_threshold"])
    hard = float(profile["hard_stop_singularity_threshold"])
    leaving = float(profile["leaving_singularity_threshold_multiplier"])
    if not all(math.isfinite(value) for value in (lower, hard, leaving)) or not (
        0.0 < lower < hard and leaving >= 1.0
    ):
        raise ValueError(
            "Servo requires finite 0 < lower < hard thresholds and leaving multiplier >= 1"
        )

    parameters = moveit_config.to_dict()
    ik_path = LaunchConfiguration("servo_kinematics_file").perform(context)
    if ik_path:
        ik = _load_yaml(Path(ik_path))
        group = profile["move_group_name"]
        if (
            not isinstance(ik, dict)
            or not isinstance(ik.get(group), dict)
            or not ik[group].get("kinematics_solver")
        ):
            raise ValueError(f"IK file must define {group}.kinematics_solver: {ik_path}")
        parameters["robot_description_kinematics"] = ik
    solver = parameters["robot_description_kinematics"][profile["move_group_name"]][
        "kinematics_solver"
    ]
    return [
        LogInfo(
            msg=f"Servo profile={profile_path}; IK={solver}; singularity lower={lower}, "
            f"hard={hard}, leaving multiplier={leaving}"
        ),
        Node(
            package="moveit_servo",
            executable="servo_node",
            name="servo_node",
            parameters=[
                parameters,
                {"moveit_servo": profile},
                {"use_sim_time": False},
            ],
            output="screen",
        ),
    ]


def generate_launch_description() -> LaunchDescription:
    config_file = LaunchConfiguration("config_file")
    cartesian_config_file = LaunchConfiguration("cartesian_config_file")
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
    package_share = Path(get_package_share_directory("multiview_teleop"))

    moveit = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [
                    FindPackageShare("ezgripper_description"),
                    "launch",
                    "ezgripper_moveit.launch.py",
                ]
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
        package="ezgripper_description",
        executable="wait_for_valid_tcp",
        output="screen",
    )
    servo = OpaqueFunction(
        function=_start_servo,
        kwargs={"moveit_config": moveit_config},
        condition=IfCondition(start_servo),
    )
    application = Node(
        package="multiview_teleop",
        executable="multiview_teleop",
        arguments=[
            "--config",
            config_file,
            "--cartesian-config",
            cartesian_config_file,
        ],
        output="screen",
        emulate_tty=True,
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "config_file",
                default_value="",
                description=(
                    "Application YAML override. An empty value uses the installed "
                    "config/application.yaml profile selector."
                ),
            ),
            DeclareLaunchArgument(
                "cartesian_config_file",
                default_value="",
                description=(
                    "Cartesian teleoperation YAML override. An empty value uses "
                    "the file selected by config/application.yaml."
                ),
            ),
            DeclareLaunchArgument(
                "start_moveit",
                default_value="true",
                description="Start the UR MoveGroup planning-scene provider.",
            ),
            DeclareLaunchArgument(
                "start_servo",
                default_value="true",
                description="Start MoveIt Servo with the scaled-controller profile.",
            ),
            DeclareLaunchArgument(
                "servo_params_file",
                default_value=str(package_share / "config" / "ur3e_servo.yaml"),
                description=(
                    "Complete Servo YAML profile (plain keys, without ros__parameters)."
                ),
            ),
            DeclareLaunchArgument(
                "servo_kinematics_file",
                default_value="",
                description=(
                    "Optional Servo-only MoveIt kinematics YAML; empty inherits the UR "
                    "solver. This is not the UR factory calibration file."
                ),
            ),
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
                OnProcessExit(
                    target_action=wait_for_tcp,
                    on_exit=after_valid_tcp(servo, application),
                )
            ),
        ]
    )
