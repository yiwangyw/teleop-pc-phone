from copy import deepcopy
import importlib.util
from pathlib import Path
from types import SimpleNamespace
from xml.etree import ElementTree

from launch import LaunchContext
import pytest
import yaml


PACKAGE_ROOT = Path(__file__).resolve().parents[1]


def _servo_launch(monkeypatch, tmp_path, *, profile_changes=None, ik=None):
    monkeypatch.setenv("ROS_LOG_DIR", str(tmp_path / "ros_logs"))
    spec = importlib.util.spec_from_file_location(
        "multiview_servo_launch", PACKAGE_ROOT / "launch" / "multiview_teleop.launch.py"
    )
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    # Inspect the parameters handed to the ROS node without starting hardware.
    monkeypatch.setattr(module, "Node", lambda **kwargs: kwargs)
    profile = yaml.safe_load((PACKAGE_ROOT / "config" / "ur3e_servo.yaml").read_text())
    profile.update(profile_changes or {})
    profile_path = tmp_path / "servo.yaml"
    profile_path.write_text(yaml.safe_dump(profile))
    context = LaunchContext()
    context.launch_configurations["servo_params_file"] = str(profile_path)
    context.launch_configurations["servo_kinematics_file"] = ""
    if ik is not None:
        ik_path = tmp_path / "ik.yaml"
        ik_path.write_text(yaml.safe_dump(ik))
        context.launch_configurations["servo_kinematics_file"] = str(ik_path)
    original = {
        "robot_description": "calibrated robot",
        "robot_description_kinematics": {
            "ur_manipulator": {"kinematics_solver": "original_solver"}
        },
    }
    config = SimpleNamespace(to_dict=lambda: deepcopy(original))
    return module, context, config, original


def test_servo_override_reaches_node_without_changing_robot_model(monkeypatch, tmp_path):
    ik = {"ur_manipulator": {"kinematics_solver": "test_solver", "epsilon": 0.00001}}
    module, context, config, original = _servo_launch(
        monkeypatch, tmp_path, profile_changes={"lower_singularity_threshold": 80.0}, ik=ik
    )
    node = module._start_servo(context, moveit_config=config)[-1]
    model, servo, _ = node["parameters"]
    assert model["robot_description"] == original["robot_description"]
    assert model["robot_description_kinematics"] == ik
    assert original["robot_description_kinematics"]["ur_manipulator"]["kinematics_solver"] == "original_solver"
    assert servo["moveit_servo"]["lower_singularity_threshold"] == 80.0
    assert servo["moveit_servo"]["hard_stop_singularity_threshold"] == 200.0
    assert servo["moveit_servo"]["check_collisions"] is True


def test_empty_servo_ik_override_preserves_existing_solver(monkeypatch, tmp_path):
    module, context, config, original = _servo_launch(monkeypatch, tmp_path)
    node = module._start_servo(context, moveit_config=config)[-1]
    assert node["parameters"][0] == original


@pytest.mark.parametrize("changes", [
    {"lower_singularity_threshold": 200.0},
    {"lower_singularity_threshold": 0.0},
    {"hard_stop_singularity_threshold": float("inf")},
    {"hard_stop_singularity_threshold": float("nan")},
    {"leaving_singularity_threshold_multiplier": 0.5},
])
def test_servo_rejects_invalid_singularity_overrides(monkeypatch, tmp_path, changes):
    module, context, config, _ = _servo_launch(monkeypatch, tmp_path, profile_changes=changes)
    with pytest.raises(ValueError, match="Servo requires finite"):
        module._start_servo(context, moveit_config=config)


def test_servo_rejects_factory_calibration_as_ik_file(monkeypatch, tmp_path):
    module, context, config, _ = _servo_launch(monkeypatch, tmp_path, ik={"kinematics": {}})
    with pytest.raises(ValueError, match="ur_manipulator.kinematics_solver"):
        module._start_servo(context, moveit_config=config)


def test_real_servo_profile_uses_pose_input_and_scaled_trajectory_controller() -> None:
    servo = yaml.safe_load(
        (PACKAGE_ROOT / "config" / "ur3e_servo.yaml").read_text(encoding="utf-8")
    )

    assert servo["move_group_name"] == "ur_manipulator"
    assert servo["pose_command_in_topic"] == "/teleop/servo_pose_target"
    assert servo["publish_period"] == 0.01
    assert servo["scale"]["linear"] == 0.10
    assert servo["scale"]["rotational"] == 0.50
    assert servo["command_out_type"] == "trajectory_msgs/JointTrajectory"
    assert (
        servo["command_out_topic"]
        == "/scaled_joint_trajectory_controller/joint_trajectory"
    )
    assert servo["use_smoothing"] is True
    assert "ButterworthFilterPlugin" in servo["smoothing_filter_plugin_name"]
    assert "forward_position_controller" not in str(servo)


def test_real_launch_starts_custom_servo_after_tcp_guard() -> None:
    launch = (PACKAGE_ROOT / "launch" / "multiview_teleop.launch.py").read_text(
        encoding="utf-8"
    )

    assert 'package="moveit_servo"' in launch
    assert 'executable="servo_node"' in launch
    assert 'name="servo_node"' in launch
    assert 'DeclareLaunchArgument(\n                "start_servo"' in launch
    assert "wait_for_valid_tcp" in launch
    assert "OnProcessExit" in launch
    assert "ezgripper_moveit.launch.py" in launch
    assert "build_moveit_config" in launch
    assert "ur3e_servo.yaml" in launch


def test_package_declares_servo_launch_dependencies_without_trajectory_messages() -> None:
    package = ElementTree.parse(PACKAGE_ROOT / "package.xml").getroot()
    dependencies = {element.text for element in package.findall("exec_depend")}

    assert {
        "ezgripper_description",
        "moveit_configs_utils",
        "moveit_servo",
        "ur_robot_driver",
    } <= dependencies
    assert "trajectory_msgs" not in dependencies
