"""Start MoveGroup only after the canonical physical TCP is qualified."""

from pathlib import Path

from ezgripper_description.launch_guard import after_valid_tcp
from ezgripper_description.paths import project_root

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from ezgripper_description.moveit_config import build_moveit_config


def generate_launch_description() -> LaunchDescription:
    package_share = Path(get_package_share_directory("ezgripper_description"))
    ur_type = LaunchConfiguration("ur_type")
    launch_rviz = LaunchConfiguration("launch_rviz")
    kinematics_params_file = LaunchConfiguration("kinematics_params_file")
    tcp_params_file = LaunchConfiguration("tcp_params_file")
    warehouse_sqlite_path = LaunchConfiguration("warehouse_sqlite_path")
    moveit_config = build_moveit_config(
        ur_type=ur_type,
        kinematics_params=kinematics_params_file,
        tcp_params_file=tcp_params_file,
    )
    wait_for_tcp = Node(
        package="ezgripper_description",
        executable="wait_for_valid_tcp",
        output="screen",
    )
    move_group = Node(
        package="moveit_ros_move_group",
        executable="move_group",
        output="screen",
        parameters=[
            moveit_config.to_dict(),
            {
                "warehouse_plugin": "warehouse_ros_sqlite::DatabaseConnection",
                "warehouse_host": warehouse_sqlite_path,
                "use_sim_time": False,
                "publish_robot_description_semantic": True,
            },
        ],
    )
    rviz = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2_moveit",
        condition=IfCondition(launch_rviz),
        arguments=[
            "-d",
            str(Path(get_package_share_directory("ur_moveit_config")) / "config" / "moveit.rviz"),
        ],
        parameters=[
            moveit_config.robot_description,
            moveit_config.robot_description_semantic,
            moveit_config.robot_description_kinematics,
            moveit_config.planning_pipelines,
            moveit_config.joint_limits,
            {"use_sim_time": False},
        ],
        output="log",
    )
    return LaunchDescription(
        [
            DeclareLaunchArgument("ur_type", default_value="ur3e"),
            DeclareLaunchArgument("launch_rviz", default_value="false"),
            DeclareLaunchArgument(
                "kinematics_params_file",
                default_value=str(project_root() / ".ur_calibration/ur3e.yaml"),
            ),
            DeclareLaunchArgument(
                "tcp_params_file",
                default_value=str(package_share / "config" / "ezgripper_tcp_v1.yaml"),
            ),
            DeclareLaunchArgument(
                "warehouse_sqlite_path",
                default_value=str(project_root() / "ros2_ws/warehouse_ros.sqlite"),
            ),
            wait_for_tcp,
            RegisterEventHandler(
                OnProcessExit(target_action=wait_for_tcp, on_exit=after_valid_tcp(move_group, rviz))
            ),
        ]
    )
