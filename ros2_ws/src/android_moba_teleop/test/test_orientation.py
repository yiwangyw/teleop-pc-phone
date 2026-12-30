from pathlib import Path

import numpy as np
import pytest

from android_moba_teleop.orientation import fixed_view_quaternion
from android_moba_teleop.protocol import ProtocolError
from android_moba_teleop.settings import ControlSettings, load_settings
from android_moba_teleop.websocket_gateway import AndroidWebSocketGateway
from multiview_teleop.adapters.mappings.existing_mapping_adapter import ExistingMappingAdapter, MappingCalibration, quat_to_matrix


CAMERA = (-0.5, 0.5, -0.5, 0.5)


def test_synthetic_camera_transform_direction_and_fixed_upright_view():
    transform = np.eye(4)
    transform[:3, :3] = quat_to_matrix(CAMERA)
    transform[:3, 3] = (-0.6, -0.3, 0.5)
    mapping = ExistingMappingAdapter({"front": MappingCalibration("front", 1920, 1440, np.eye(3), np.zeros(5), transform)})
    q_view = fixed_view_quaternion(mapping.camera_orientation_in_base("front"), 0)
    expected = (0.5, -0.5, -0.5, 0.5)
    assert abs(np.dot(q_view, expected)) == pytest.approx(1.0)
    np.testing.assert_allclose(quat_to_matrix(q_view), transform[:3, :3] @ np.diag([1, -1, -1]), atol=1e-14)
    origin = np.array(mapping.camera_point_to_base("front", (0, 0, 0)))
    right = np.array(mapping.camera_point_to_base("front", (1, 0, 0))) - origin
    np.testing.assert_allclose(right, quat_to_matrix(q_view)[:, 0], atol=1e-14)


@pytest.mark.parametrize("rotation", [0, 90, 180, 270])
def test_view_axes_follow_clockwise_display_quarter_turns(rotation):
    view = quat_to_matrix(fixed_view_quaternion((0, 0, 0, 1), rotation))
    expected_right = {0: [1, 0, 0], 90: [0, -1, 0], 180: [-1, 0, 0], 270: [0, 1, 0]}[rotation]
    np.testing.assert_allclose(view[:, 0], expected_right, atol=1e-14)
    np.testing.assert_allclose(view[:, 2], [0, 0, -1], atol=1e-14)
    assert np.linalg.det(view) == pytest.approx(1.0)


def test_mapping_rejects_a_reflection_instead_of_converting_it_to_quaternion():
    mapping = ExistingMappingAdapter({"front": MappingCalibration("front", 10, 10, np.eye(3), np.zeros(5), np.diag([1, 1, -1, 1]))})
    with pytest.raises(RuntimeError, match="proper rotation"):
        mapping.camera_orientation_in_base("front")


@pytest.mark.parametrize("values", [
    {"pitch_sign": 0}, {"yaw_sign": True}, {"roll_axis": [0, 0, 0]},
    {"roll_axis": [1, 0]}, {"roll_axis": [0, float("nan"), 0]},
    {"pitch_speed_rad_s": 1.1}, {"yaw_speed_rad_s": -1},
    {"roll_sensitivity": float("inf")}, {"max_increment_rad": 0.2},
    {"max_angular_speed_rad_s": 1.01}, {"input_timeout_s": 180},
])
def test_orientation_settings_reject_unsafe_or_invalid_values(values):
    with pytest.raises(ValueError):
        ControlSettings(0.05, **values)


def test_roll_axis_configuration_is_normalized():
    assert ControlSettings(0.05, roll_axis=(0, 0, 4)).roll_axis == (0, 0, 1)


def test_gateway_rejects_mirroring_or_display_changes_without_opening_network():
    settings = load_settings(Path(__file__).parents[1] / "config/android_moba_teleop.yaml")
    gateway = object.__new__(AndroidWebSocketGateway)
    gateway.settings = settings
    gateway._auth_token = "a" * 64
    hello = dict(token="a" * 64, physical_camera_id=settings.camera.physical_camera_id,
                 width=settings.camera.width, height=settings.camera.height,
                 display_rotation_degrees_cw=0, preview_mirrored=False)
    gateway._validate_hello(hello)
    for changes in (dict(preview_mirrored=True), dict(display_rotation_degrees_cw=90)):
        with pytest.raises(ProtocolError, match="preview|rotation"):
            gateway._validate_hello({**hello, **changes})
