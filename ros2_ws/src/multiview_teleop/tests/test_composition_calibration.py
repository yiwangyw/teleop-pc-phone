"""Validate control-camera calibration without requiring calibrated previews."""

from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

import cv2
import numpy as np
import pytest
import yaml

from multiview_teleop.bootstrap import composition_root
from multiview_teleop.bootstrap.config_loader import load_configuration
from multiview_teleop.domain.errors import ConfigurationError
from multiview_teleop.domain.pose import Pose3D
from test_teleop_pipeline import FakeCommandPort, FakeStatePort, FakeTrajectoryPort


PACKAGE_ROOT = Path(__file__).resolve().parents[1]


@pytest.fixture
def desktop_config(tmp_path, monkeypatch):
    config = load_configuration(PACKAGE_ROOT / "config/application.yaml")
    intrinsics = tmp_path / "intrinsics.yaml"
    storage = cv2.FileStorage(str(intrinsics), cv2.FILE_STORAGE_WRITE)
    storage.write("camera_matrix", np.array([[800., 0., 640.], [0., 800., 360.], [0., 0., 1.]]))
    storage.write("distortion_coefficients", np.zeros((1, 5)))
    storage.write("image_width", 1280)
    storage.write("image_height", 720)
    storage.release()
    paths = []
    for calibration in config.camera_calibrations:
        path = tmp_path / f"{calibration.camera_id}.calib"
        document = {
            "parameters": {
                "calibration_type": "eye_on_base",
                "robot_base_frame": "base",
                "robot_effector_frame": "tool0" if calibration.camera_id == "top" else "ezgripper_tcp",
                "tracking_base_frame": calibration.optical_frame,
            },
            "transform": {
                "translation": {"x": 0., "y": 0., "z": 0.},
                "rotation": {"x": 0., "y": 0., "z": 0., "w": 1.},
            },
        }
        if calibration.camera_id == "front":
            document["transform"]["translation"]["x"] = -0.3
        elif calibration.camera_id == "side":
            # Optical right -> base Y, down -> base Z, depth -> base X.
            document["transform"] = {
                "translation": {"x": -0.6, "y": 0., "z": 0.3},
                "rotation": {"x": 0.5, "y": 0.5, "z": 0.5, "w": 0.5},
            }
        path.write_text(yaml.safe_dump(document), encoding="utf-8")
        paths.append(replace(calibration, intrinsics_file=intrinsics, handeye_calibration_file=path))
    config = replace(config, camera_calibrations=tuple(paths))
    monkeypatch.setattr(composition_root, "load_configuration", lambda *args: config)
    backend = SimpleNamespace(
        state_port=FakeStatePort(Pose3D(-0.3, 0., 0.3, 0., 0., 0., 1., "base", 1.)),
        command_port=FakeCommandPort(),
    )
    create_backend = Mock(return_value=backend)
    monkeypatch.setattr(composition_root, "register_robot_adapters", lambda registry: None)
    monkeypatch.setattr(composition_root.AdapterRegistry, "create", create_backend)
    monkeypatch.setattr(composition_root, "ExistingTrajectoryAdapter", lambda command: FakeTrajectoryPort())
    return config, create_backend


@pytest.mark.parametrize("overview_files", ["legacy", "missing"])
def test_both_control_views_work_with_uncalibrated_top(desktop_config, overview_files):
    config, _ = desktop_config
    if overview_files == "missing":
        for calibration in config.camera_calibrations:
            if calibration.camera_id == "top":
                calibration.handeye_calibration_file.unlink()
    composition = composition_root.compose_application("unused.yaml")

    assert set(composition.camera_sources) == {"front", "top", "side"}
    assert not composition.session.enabled
    assert composition.session.set_enabled(True).accepted
    assert composition.session.begin_xy_drag("front", 640., 360.).accepted
    assert composition.session.begin_xy_drag("side", 320., 180.).accepted
    result = composition.session.begin_xy_drag("top", 320., 180.)
    assert not result.accepted
    assert result.status == "mapping_rejected"


@pytest.mark.parametrize("camera_id,width,height,depth_position", [
    ("front", 1280, 720, (-0.3, 0.0, 0.8)),
    ("side", 640, 360, (0.2, 0.0, 0.3)),
])
def test_desktop_controls_cross_former_workspace(
    desktop_config, camera_id, width, height, depth_position
):
    original, create_backend = desktop_config
    desktop = composition_root.compose_application("unused.yaml")
    descriptor = create_backend.call_args.args[1]
    assert descriptor is desktop.config.robot is desktop.session._descriptor
    assert descriptor.workspace is None
    assert original.robot.workspace is not None
    assert descriptor.joints == original.robot.joints
    assert create_backend.call_args.args[2] == original.robot_settings

    assert desktop.session.set_enabled(True).accepted
    controls = desktop.input_controller
    assert controls.select_main_camera(camera_id).accepted
    controls.set_main_focus(True)
    controls.wheel(100.0)
    assert desktop.session.publish_target_sample().accepted
    depth_target = desktop.trajectory.poses[-1]
    assert (depth_target.x, depth_target.y, depth_target.z) == pytest.approx(depth_position)
    assert not original.robot.workspace.contains(*depth_position)

    # Simulate fresh measured feedback at the new pose, then start another drag.
    state_port = desktop.backend.state_port
    state_port.state = replace(state_port.state, actual_pose=depth_target)
    controls.begin_drag(width / 2, height / 2, width, height)
    for _ in range(10):
        assert controls.drag_to(width - 1.0, height / 2, width, height).accepted
    assert desktop.session.publish_target_sample().accepted
    drag_target = desktop.trajectory.poses[-1]
    position = (drag_target.x, drag_target.y, drag_target.z)
    assert not original.robot.workspace.contains(*position)

    controls.end_drag()
    controls.key_pressed("Q")
    controls.rotation_tick()
    controls.key_released("Q")
    assert desktop.session.publish_target_sample().accepted
    rotated = desktop.trajectory.poses[-1]
    assert (rotated.x, rotated.y, rotated.z) == pytest.approx(position)
    assert rotated.quaternion != pytest.approx(drag_target.quaternion)


@pytest.mark.parametrize("field,value", [
    ("robot_effector_frame", "tool0"),
    ("robot_base_frame", "wrong_base"),
    ("tracking_base_frame", "camera_video2_optical_frame"),
])
@pytest.mark.parametrize("camera_id", ["front", "side"])
def test_invalid_control_frames_fail_before_creating_robot_backend(desktop_config, field, value, camera_id):
    config, create_backend = desktop_config
    path = next(item.handeye_calibration_file for item in config.camera_calibrations if item.camera_id == camera_id)
    document = yaml.safe_load(path.read_text(encoding="utf-8"))
    document["parameters"][field] = value
    path.write_text(yaml.safe_dump(document), encoding="utf-8")
    original = path.read_bytes()

    with pytest.raises(ConfigurationError, match="invalid easy_handeye2 calibration"):
        composition_root.compose_application("unused.yaml")
    create_backend.assert_not_called()
    assert path.read_bytes() == original


@pytest.mark.parametrize("camera_id", ["front", "side"])
def test_missing_control_calibration_fails_before_backend(desktop_config, camera_id):
    config, create_backend = desktop_config
    path = next(item.handeye_calibration_file for item in config.camera_calibrations if item.camera_id == camera_id)
    path.unlink()
    with pytest.raises(ConfigurationError, match="hand-eye calibration does not exist"):
        composition_root.compose_application("unused.yaml")
    create_backend.assert_not_called()
