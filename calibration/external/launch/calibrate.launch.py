"""Launch external AprilTag tracking, MoveIt, and easy_handeye2 calibration."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    package_share = FindPackageShare("teleop_fps_external_calibration")
    config_file = PathJoinSubstitution(
        [package_share, "config", "external_camera.yaml"]
    )
    camera_device = LaunchConfiguration("camera_device")
    camera_frame = LaunchConfiguration("camera_frame")
    intrinsics_file = LaunchConfiguration("intrinsics_file")
    calibration_name = LaunchConfiguration("calibration_name")
    start_moveit = LaunchConfiguration("start_moveit")
    launch_rviz = LaunchConfiguration("launch_rviz")

    tracker = Node(
        package="teleop_fps_external_calibration",
        executable="apriltag_tf_tracker",
        name="apriltag_tf_tracker",
        output="screen",
        parameters=[
            config_file,
            {
                "camera_device": camera_device,
                "camera_frame": camera_frame,
                "intrinsics_file": intrinsics_file,
            },
        ],
    )
    handeye_parameters = {
        "name": calibration_name,
        "calibration_type": "eye_on_base",
        "robot_base_frame": "base",
        "robot_effector_frame": "ezgripper_tcp",
        "tracking_base_frame": camera_frame,
        "tracking_marker_frame": "tag_0",
    }
    handeye_server = Node(
        package="easy_handeye2",
        executable="handeye_server",
        name="handeye_server",
        output="screen",
        parameters=[handeye_parameters],
    )
    handeye_gui = Node(
        package="easy_handeye2",
        executable="rqt_calibrator.py",
        # Jazzy's Qt5 bindings belong to Ubuntu Python, even when colcon
        # generated this executable with a Conda interpreter in its shebang.
        prefix="/usr/bin/python3",
        name="handeye_rqt_calibrator",
        output="screen",
        parameters=[handeye_parameters],
    )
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
            "ur_type": "ur3e",
            "launch_rviz": launch_rviz,
        }.items(),
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument("camera_device", default_value="/dev/v4l/by-id/REPLACE_TOP"),
            DeclareLaunchArgument(
                "camera_frame", default_value="camera_video2_optical_frame"
            ),
            DeclareLaunchArgument("intrinsics_file"),
            DeclareLaunchArgument(
                "calibration_name", default_value="ur3e_external_video2"
            ),
            DeclareLaunchArgument("start_moveit", default_value="true"),
            DeclareLaunchArgument("launch_rviz", default_value="false"),
            moveit,
            tracker,
            handeye_server,
            handeye_gui,
        ]
    )
