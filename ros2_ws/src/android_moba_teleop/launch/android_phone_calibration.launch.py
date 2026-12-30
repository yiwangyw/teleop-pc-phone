from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    package_share = Path(get_package_share_directory("android_moba_teleop"))
    tracker_config = LaunchConfiguration("tracker_config")
    calibration_name = LaunchConfiguration("calibration_name")
    camera_frame = LaunchConfiguration("camera_frame")
    start_moveit = LaunchConfiguration("start_moveit")
    launch_rviz = LaunchConfiguration("launch_rviz")
    handeye_parameters = {
        "name": calibration_name,
        "calibration_type": "eye_on_base",
        "robot_base_frame": "base",
        "robot_effector_frame": "ezgripper_tcp",
        "tracking_base_frame": camera_frame,
        "tracking_marker_frame": "tag_0",
        # Synchronize the low-rate phone tracker and robot at the newest time
        # present in both TF buffers.  A freshness bound prevents a stopped or
        # lost phone stream from being accepted as a manual sample.
        "sampling_sync_mode": "latest_common",
        # The 5 Hz JPEG path includes encode, Wi-Fi, decode, and detection
        # latency.  One second leaves enough margin between the GUI's readiness
        # poll and the subsequent button click while still rejecting a stopped
        # stream well before it could be mistaken for a new manual pose.
        "sampling_max_age_s": 1.0,
    }
    moveit = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [FindPackageShare("ezgripper_description"), "launch", "ezgripper_moveit.launch.py"]
            )
        ),
        condition=IfCondition(start_moveit),
        launch_arguments={"ur_type": "ur3e", "launch_rviz": launch_rviz}.items(),
    )
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "tracker_config",
                default_value=str(package_share / "config" / "phone_calibration.yaml"),
            ),
            DeclareLaunchArgument("calibration_name", default_value="ur3e_android_phone"),
            DeclareLaunchArgument(
                "camera_frame", default_value="android_phone_camera_optical_frame"
            ),
            DeclareLaunchArgument("start_moveit", default_value="true"),
            DeclareLaunchArgument("launch_rviz", default_value="false"),
            moveit,
            Node(
                package="android_moba_teleop",
                executable="phone_apriltag_tracker",
                name="phone_apriltag_tracker",
                parameters=[tracker_config],
                output="screen",
            ),
            Node(
                package="easy_handeye2",
                executable="handeye_server",
                name="handeye_server",
                parameters=[handeye_parameters],
                output="screen",
            ),
            Node(
                package="easy_handeye2",
                executable="rqt_calibrator.py",
                name="handeye_rqt_calibrator",
                parameters=[handeye_parameters],
                output="screen",
            ),
        ]
    )
