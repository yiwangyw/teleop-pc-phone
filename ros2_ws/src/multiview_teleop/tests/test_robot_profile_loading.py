from __future__ import annotations

from pathlib import Path

import yaml

from multiview_teleop.bootstrap.config_loader import load_configuration


PACKAGE_ROOT = Path(__file__).resolve().parents[1]


def test_active_profiles_load_real_ur3e_and_three_cameras(monkeypatch) -> None:
    for role in ("FRONT", "SIDE", "TOP"):
        monkeypatch.delenv(f"TELEOP_CAMERA_{role}", raising=False)
    config = load_configuration(PACKAGE_ROOT / "config" / "application.yaml")

    assert config.active_robot_profile == "ur3e"
    assert config.active_camera_profile == "lab_three_rgb"
    assert config.robot.display_name == "UR3e"
    assert config.robot.backend_name == "ur_ros2"
    assert config.robot.base_frame == "base"
    assert config.robot.tool_frame == "ezgripper_tcp"
    assert config.robot_settings["servo_pose_topic"] == "/teleop/servo_pose_target"
    assert config.robot_settings["servo_node"] == "/servo_node"
    assert config.cartesian.input_sample_hz == 50.0
    assert config.cartesian.reference_rate == 100.0
    assert config.cartesian.rolling_window_size == 4
    assert config.cartesian.target_buffer_delay == 0.04
    assert config.cartesian.catchup_enter_delay == 0.08
    assert config.cartesian.catchup_exit_delay == 0.04
    assert config.cartesian.maximum_command_age == 0.15
    assert config.cartesian.max_position_lead == 0.02
    assert config.cartesian.max_orientation_lead == 0.10
    assert config.cartesian.catchup_rate == 2.0
    assert config.control.rotation_step_deg == 2.0
    assert config.control.rotation_speed_scale == 0.5
    assert config.control.rotation_frame == "view"
    assert (config.keys.roll_negative, config.keys.roll_positive) == ("Q", "E")
    assert (config.keys.pitch_positive, config.keys.pitch_negative) == ("W", "S")
    assert (config.keys.yaw_negative, config.keys.yaw_positive) == ("A", "D")
    assert config.control.mouse_xy_deadband_px == 2.0
    assert config.control.mouse_xy_filter_alpha == 0.35
    assert config.control.velocity_scale == 0.10
    assert config.keys.gripper_close == "SPACE"
    assert config.keys.gripper_open == "TAB"
    assert config.robot_settings["gripper_open_service"] == "/ezgripper/open"
    assert config.robot_settings["gripper_close_service"] == "/ezgripper/close"
    assert (
        config.robot_settings["tcp_frame_valid_topic"]
        == "/ezgripper/tcp_frame_valid"
    )
    assert [joint.name for joint in config.robot.joints] == [
        "shoulder_pan_joint",
        "shoulder_lift_joint",
        "elbow_joint",
        "wrist_1_joint",
        "wrist_2_joint",
        "wrist_3_joint",
    ]
    assert {camera.role: camera.device for camera in config.cameras} == {
        "front": "/dev/v4l/by-id/REPLACE_FRONT",
        "top": "/dev/v4l/by-id/REPLACE_TOP",
        "side": "/dev/v4l/by-id/REPLACE_SIDE",
    }
    assert {
        camera.role: (camera.width, camera.height) for camera in config.cameras
    } == {
        "front": (1280, 720),
        "top": (640, 360),
        "side": (640, 360),
    }
    assert {
        path.camera_id: path.optical_frame for path in config.camera_calibrations
    } == {
        "front": "camera_video6_optical_frame",
        "top": "camera_video2_optical_frame",
        "side": "camera_video4_optical_frame",
    }
    for calibration in config.camera_calibrations:
        profile = calibration.optical_frame.split("_")[1]
        assert calibration.intrinsics_file == (
            PACKAGE_ROOT.parents[2] / "calibration/intrinsic" / calibration.camera_id
            / f"camera_{profile}_intrinsics.yaml"
        )
        assert calibration.handeye_calibration_file.name == f"ur3e_external_{profile}.calib"


def test_robot_frames_and_runtime_endpoints_come_from_cartesian_config(
    tmp_path: Path,
) -> None:
    config_directory = tmp_path / "config"
    (config_directory / "robots").mkdir(parents=True)
    (config_directory / "cameras").mkdir()
    application = yaml.safe_load(
        (PACKAGE_ROOT / "config" / "application.yaml").read_text(encoding="utf-8")
    )
    application["active_robot_profile"] = "other"
    robot = {
        "robot_id": "other",
        "display_name": "Other Robot",
        "backend": "other_backend",
        "orientation_representation": "quaternion_xyzw",
        "joints": [
            {
                "name": "axis",
                "display_name": "Axis",
                "position_min": -1.0,
                "position_max": 1.0,
            }
        ],
        "capabilities": {
            "target_pose_command": True,
            "hold": False,
            "clear_pending_commands": True,
            "speed_scale": False,
            "joint_telemetry": True,
        },
        "workspace": {"x": [-1.0, 1.0], "y": [-1.0, 1.0], "z": [0.0, 2.0]},
    }
    cartesian = yaml.safe_load(
        (PACKAGE_ROOT / "config" / "cartesian_teleop.yaml").read_text(
            encoding="utf-8"
        )
    )
    parameters = cartesian["cartesian_teleop"]["ros__parameters"]
    parameters["base_frame"] = "world"
    parameters["tip_link"] = "tcp"
    (config_directory / "application.yaml").write_text(
        yaml.safe_dump(application), encoding="utf-8"
    )
    (config_directory / "robots" / "other.yaml").write_text(
        yaml.safe_dump(robot), encoding="utf-8"
    )
    (config_directory / "cartesian_teleop.yaml").write_text(
        yaml.safe_dump(cartesian), encoding="utf-8"
    )
    (config_directory / "cameras" / "lab_three_rgb.yaml").write_text(
        (PACKAGE_ROOT / "config" / "cameras" / "lab_three_rgb.yaml").read_text(
            encoding="utf-8"
        ),
        encoding="utf-8",
    )

    loaded = load_configuration(config_directory / "application.yaml")

    assert loaded.robot.backend_name == "other_backend"
    assert loaded.robot.base_frame == "world"
    assert loaded.robot.tool_frame == "tcp"
    assert loaded.robot_settings["base_frame"] == "world"
    assert loaded.robot_settings["tip_link"] == "tcp"
    assert len(loaded.robot.joints) == 1


def test_local_devices_and_root_can_be_set_without_editing_source(tmp_path, monkeypatch):
    monkeypatch.setenv("TELEOP_ROOT", str(tmp_path))
    for role in ("front", "side", "top"):
        monkeypatch.setenv(f"TELEOP_CAMERA_{role.upper()}", f"/dev/{role}")
    config = load_configuration(PACKAGE_ROOT / "config/application.yaml")
    assert all(camera.device == f"/dev/{camera.role}" for camera in config.cameras)
    for calibration in config.camera_calibrations:
        assert calibration.intrinsics_file.is_relative_to(tmp_path)
        assert calibration.handeye_calibration_file.is_relative_to(tmp_path)
