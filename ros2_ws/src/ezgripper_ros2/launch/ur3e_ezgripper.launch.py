from ezgripper_description.paths import project_root
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    LaunchConfiguration,
    PathJoinSubstitution,
)
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    robot_ip = LaunchConfiguration("robot_ip")
    kinematics_params_file = LaunchConfiguration("kinematics_params_file")
    gripper_port = LaunchConfiguration("gripper_port")
    launch_rviz = LaunchConfiguration("launch_rviz")
    start_robot = LaunchConfiguration("start_robot")
    start_gripper = LaunchConfiguration("start_gripper")
    controllers_file = PathJoinSubstitution(
        [FindPackageShare("ezgripper_ros2"), "config", "ur_controllers_servo.yaml"]
    )

    robot_driver = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [FindPackageShare("ur_robot_driver"), "launch", "ur_control.launch.py"]
            )
        ),
        condition=IfCondition(start_robot),
        launch_arguments={
            "ur_type": "ur3e",
            "robot_ip": robot_ip,
            "kinematics_params_file": kinematics_params_file,
            "description_launchfile": PathJoinSubstitution(
                [
                    FindPackageShare("ezgripper_description"),
                    "launch",
                    "ur3e_ezgripper_rsp.launch.py",
                ]
            ),
            "use_mock_hardware": "false",
            "headless_mode": "false",
            "initial_joint_controller": "scaled_joint_trajectory_controller",
            "controllers_file": controllers_file,
            "activate_joint_controller": "true",
            "launch_rviz": launch_rviz,
            "launch_dashboard_client": "true",
        }.items(),
    )
    gripper_driver = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [FindPackageShare("ezgripper_ros2"), "launch", "ezgripper.launch.py"]
            )
        ),
        condition=IfCondition(start_gripper),
        launch_arguments={"port": gripper_port}.items(),
    )
    tcp_guard = Node(
        package="ezgripper_description",
        executable="tcp_frame_guard",
        name="ezgripper_tcp_frame_guard",
        output="screen",
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "robot_ip",
                description="IP address of the physical UR3e controller.",
            ),
            DeclareLaunchArgument(
                "kinematics_params_file",
                default_value=PathJoinSubstitution(
                    [
                        str(project_root()),
                        ".ur_calibration",
                        "ur3e.yaml",
                    ]
                ),
                description="Absolute path to this UR3e's extracted calibration YAML.",
            ),
            DeclareLaunchArgument(
                "gripper_port",
                default_value="/dev/ttyUSB0",
                description="EZGripper USB-to-RS485 serial device on the ROS PC.",
            ),
            DeclareLaunchArgument(
                "launch_rviz",
                default_value="false",
                description="Start RViz with the UR driver.",
            ),
            DeclareLaunchArgument(
                "start_robot",
                default_value="true",
                description="Start the physical UR3e driver.",
            ),
            DeclareLaunchArgument(
                "start_gripper",
                default_value="true",
                description="Start the EZGripper serial driver.",
            ),
            robot_driver,
            gripper_driver,
            tcp_guard,
        ]
    )
