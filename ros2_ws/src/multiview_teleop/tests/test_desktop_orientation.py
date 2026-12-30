"""Desktop keyboard-to-pose tests using fake hardware and calibrated view axes."""

import math
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from multiview_teleop.adapters.mappings.existing_mapping_adapter import ExistingMappingAdapter, quat_to_matrix
from multiview_teleop.bootstrap import composition_root
from multiview_teleop.domain.pose import Pose3D, quaternion_from_rpy
from test_teleop_pipeline import (
    FakeCommandPort, FakeStatePort, FakeTrajectoryPort, calibrated_mapping,
)


PACKAGE_ROOT = Path(__file__).resolve().parents[1]
STEP = math.radians(1.0)


def rx(angle):
    c, s = math.cos(angle), math.sin(angle)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def ry(angle):
    c, s = math.cos(angle), math.sin(angle)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def rz(angle):
    c, s = math.cos(angle), math.sin(angle)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


@pytest.fixture(params=[
    (role, rpy) for role in ("front", "side")
    for rpy in ((0.0, 0.0, 0.0), (0.4, -0.7, 1.2))
])
def desktop(request, monkeypatch):
    role, rpy = request.param
    camera_q = quaternion_from_rpy(*rpy)
    camera_transform = np.eye(4)
    camera_transform[:3, :3] = quat_to_matrix(camera_q)
    camera_transform[:3, 3] = (-0.3, 0.0, 0.0)
    mapping = calibrated_mapping(camera_transform)
    front = mapping._calibrations["front"]
    side_transform = camera_transform.copy()
    side_transform[:3, :3] = camera_transform[:3, :3] @ ry(0.9)
    mapping = ExistingMappingAdapter({
        "front": front,
        "side": replace(front, camera_id="side", base_to_camera=side_transform),
    })
    actual = Pose3D(-0.3, 0.0, 0.3, *quaternion_from_rpy(0.6, -0.3, 0.8), "base", 1.0)
    backend = SimpleNamespace(state_port=FakeStatePort(actual), command_port=FakeCommandPort())
    trajectory = FakeTrajectoryPort()
    monkeypatch.setattr(composition_root, "register_robot_adapters", lambda registry: None)
    monkeypatch.setattr(composition_root.AdapterRegistry, "create", lambda *args: backend)
    monkeypatch.setattr(composition_root.ExistingMappingAdapter, "from_files", lambda *args, **kwargs: mapping)
    monkeypatch.setattr(composition_root, "ExistingTrajectoryAdapter", lambda command: trajectory)
    monkeypatch.setattr(composition_root, "OpenCVCameraSource", lambda camera: None)
    composition = composition_root.compose_application(PACKAGE_ROOT / "config/application.yaml")
    assert composition.input_controller.select_main_camera(role).accepted
    assert composition.session.set_enabled(True).accepted
    composition.input_controller.set_front_focus(True)
    # Independent matrix convention: optical X right, Y down, Z into the scene.
    transform = camera_transform if role == "front" else side_transform
    view = transform[:3, :3] @ np.diag([1.0, -1.0, -1.0])
    return composition, trajectory, actual, view


@pytest.mark.parametrize("key,view_delta,tool_delta", [
    ("Q", np.eye(3), rz(-STEP)),
    ("E", np.eye(3), rz(STEP)),
    ("W", rx(-STEP), np.eye(3)),
    ("S", rx(STEP), np.eye(3)),
    ("A", ry(-STEP), np.eye(3)),
    ("D", ry(STEP), np.eye(3)),
])
def test_configured_keys_rotate_about_main_view_or_tcp_z(desktop, key, view_delta, tool_delta):
    composition, trajectory, actual, view = desktop
    controller = composition.input_controller
    controller.key_pressed(key.lower())
    controller.rotation_tick()
    composition.session.publish_target_sample()
    target = trajectory.poses[-1]
    expected = view @ view_delta @ view.T @ quat_to_matrix(actual.quaternion) @ tool_delta
    np.testing.assert_allclose(quat_to_matrix(target.quaternion), expected, atol=1e-14)
    assert (target.x, target.y, target.z) == (actual.x, actual.y, actual.z)
    if key in {"Q", "E"}:
        np.testing.assert_allclose(
            quat_to_matrix(target.quaternion)[:, 2],
            quat_to_matrix(actual.quaternion)[:, 2], atol=1e-14,
        )
    controller.key_released(key)
    controller.rotation_tick()
    assert composition.session.publish_target_sample() is None


def test_combined_input_accumulates_from_target_with_fixed_view_axes(desktop):
    composition, trajectory, actual, view = desktop
    controller = composition.input_controller
    expected = quat_to_matrix(actual.quaternion)
    # Measured pose remains stationary throughout. Roll changes the TCP axes,
    # but subsequent W/D must still rotate about the original camera view axes.
    for key in ("E", "W", "D"):
        controller.key_pressed(key)
    for _ in range(250):
        controller.rotation_tick()
        expected = view @ ry(STEP) @ rx(-STEP) @ view.T @ expected @ rz(STEP)
    composition.session.publish_target_sample()
    target = trajectory.poses[-1]
    np.testing.assert_allclose(quat_to_matrix(target.quaternion), expected, atol=1e-12)
    assert np.linalg.norm(target.quaternion) == pytest.approx(1.0, abs=1e-14)
    assert (target.x, target.y, target.z) == (actual.x, actual.y, actual.z)


def test_opposing_keys_and_focus_loss_stop_desktop_rotation(desktop):
    composition, trajectory, _, _ = desktop
    controller = composition.input_controller
    for key in "QEWSAD":
        controller.key_pressed(key)
    controller.rotation_tick()
    assert composition.session.publish_target_sample() is None
    controller.key_released("S")
    controller.rotation_tick()
    composition.session.publish_target_sample()
    assert len(trajectory.poses) == 1
    controller.set_front_focus(False)
    controller.rotation_tick()
    controller.set_front_focus(True)
    controller.rotation_tick()
    assert composition.session.publish_target_sample() is None
