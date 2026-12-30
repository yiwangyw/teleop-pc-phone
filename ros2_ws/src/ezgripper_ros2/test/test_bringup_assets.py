from pathlib import Path
from xml.etree import ElementTree

import yaml


PACKAGE_ROOT = Path(__file__).resolve().parents[1]


def test_combined_bringup_starts_ur3e_and_ezgripper() -> None:
    launch = (PACKAGE_ROOT / "launch" / "ur3e_ezgripper.launch.py").read_text()

    assert 'FindPackageShare("ur_robot_driver")' in launch
    assert '"ur_type": "ur3e"' in launch
    assert '"robot_ip": robot_ip' in launch
    assert '"kinematics_params_file": kinematics_params_file' in launch
    assert (
        '"initial_joint_controller": "scaled_joint_trajectory_controller"'
        in launch
    )
    assert '"controllers_file": controllers_file' in launch
    assert '"ur_controllers_servo.yaml"' in launch
    assert 'FindPackageShare("ezgripper_ros2")' in launch
    assert 'FindPackageShare("ezgripper_description")' in launch
    assert 'executable="tcp_frame_guard"' in launch
    assert '"description_launchfile"' in launch
    assert 'default_value="/dev/ttyUSB0"' in launch
    assert 'launch_arguments={"port": gripper_port}.items()' in launch
    assert '"ssh"' not in launch


def test_real_ur_controller_accepts_streaming_servo_terminal_velocity() -> None:
    config = yaml.safe_load(
        (PACKAGE_ROOT / "config" / "ur_controllers_servo.yaml").read_text()
    )

    controller = config["scaled_joint_trajectory_controller"]["ros__parameters"]
    assert controller["allow_nonzero_velocity_at_trajectory_end"] is True
    assert controller["command_interfaces"] == ["position"]
    assert (
        config["controller_manager"]["ros__parameters"]
        ["scaled_joint_trajectory_controller"]["type"]
        == "ur_controllers/ScaledJointTrajectoryController"
    )


def test_package_declares_robot_driver_runtime_dependency() -> None:
    package = ElementTree.parse(PACKAGE_ROOT / "package.xml").getroot()
    dependencies = {element.text for element in package.findall("exec_depend")}

    assert "ur_robot_driver" in dependencies
    assert "ezgripper_description" in dependencies
