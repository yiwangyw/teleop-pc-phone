import math

import numpy as np
import pytest

from multiview_teleop.adapters.mappings.existing_mapping_adapter import quat_to_matrix
from multiview_teleop.domain.pose import (
    Pose3D, multiply_quaternions, quaternion_from_axis_angle, quaternion_inverse,
)
from test_teleop_pipeline import calibrated_mapping, teleop_session


def rx(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def ry(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def rz(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def test_hamilton_product_has_requested_active_rotation_convention():
    qx = quaternion_from_axis_angle((1, 0, 0), 0.63)
    qy = quaternion_from_axis_angle((0, 1, 0), -0.42)
    np.testing.assert_allclose(quat_to_matrix(multiply_quaternions(qy, qx)), ry(-0.42) @ rx(0.63), atol=1e-14)
    np.testing.assert_allclose(quat_to_matrix(quaternion_inverse(qx)), rx(0.63).T, atol=1e-14)


def test_combined_hybrid_rotation_is_at_latest_target_tcp_with_lagging_feedback():
    actual = Pose3D(-0.3, 0.0, 0.3, 0.3, -0.2, 0.4, 0.8, "base", 1.0)
    session, trajectory = teleop_session(actual, calibrated_mapping())
    q_view = (0.5, -0.5, -0.5, 0.5)
    view = quat_to_matrix(q_view)
    expected = quat_to_matrix(actual.quaternion)
    for _ in range(250):
        assert session.rotate_hybrid(q_view, (0, 0, 1), -0.009, 0.005, 0.012).accepted
        expected = view @ ry(0.005) @ rx(-0.009) @ view.T @ expected @ rz(0.012)
    assert trajectory.poses == []
    session.publish_target_sample()
    target = trajectory.poses[-1]
    np.testing.assert_allclose(quat_to_matrix(target.quaternion), expected, atol=1e-12)
    assert (target.x, target.y, target.z) == (actual.x, actual.y, actual.z)
    assert np.linalg.norm(target.quaternion) == pytest.approx(1.0, abs=1e-14)
    assert session.publish_target_sample() is None


def test_direction_signs_at_documented_reference_pose():
    view = (0.5, -0.5, -0.5, 0.5)
    reference = Pose3D(-0.35, 0, 0.30, *view, "base", 1.0)
    # E aligned with V: +Z points at the observer, +X right, +Y up.
    for pitch, yaw, roll, component, sign in [(-0.05, 0, 0, 1, 1), (0.05, 0, 0, 1, -1), (0, 0.05, 0, 0, 1), (0, -0.05, 0, 0, -1)]:
        session, trajectory = teleop_session(reference, calibrated_mapping())
        session.rotate_hybrid(view, (0, 0, 1), pitch, yaw, roll)
        session.publish_target_sample()
        approach_in_view = quat_to_matrix(view).T @ quat_to_matrix(trajectory.poses[-1].quaternion)[:, 2]
        assert sign * approach_in_view[component] > 0
    session, trajectory = teleop_session(reference, calibrated_mapping())
    session.rotate_hybrid(view, (0, 0, 1), 0, 0, 0.05)
    session.publish_target_sample()
    local_x_in_view = quat_to_matrix(view).T @ quat_to_matrix(trajectory.poses[-1].quaternion)[:, 0]
    assert local_x_in_view[1] > 0  # counterclockwise about +Z toward observer


def test_roll_keeps_approach_direction_at_arbitrary_pose_and_axis():
    actual = Pose3D(-0.3, 0, 0.3, 0.3, 0.1, 0.7, 0.5, "base", 1)
    session, trajectory = teleop_session(actual, calibrated_mapping())
    axis = np.array([1.0, 2.0, -3.0]) / math.sqrt(14)
    session.rotate_hybrid((0, 0, 0, 1), tuple(axis), 0, 0, 0.8)
    session.publish_target_sample()
    np.testing.assert_allclose(quat_to_matrix(trajectory.poses[-1].quaternion) @ axis, quat_to_matrix(actual.quaternion) @ axis, atol=1e-14)


def test_drag_orientation_preservation_is_opt_in_and_local_rotation_is_unchanged():
    actual = Pose3D(-0.3, 0, 0.3, 0, 0, 0, 1, "base", 1)
    session, trajectory = teleop_session(actual, calibrated_mapping())
    session.rotate_hybrid((0, 0, 0, 1), (0, 0, 1), 0, 0, 0.1)
    session.begin_xy_drag("front", 500, 500, preserve_target_orientation=True)
    session.update_xy("front", 600, 500)
    session.rotate_hybrid((0, 0, 0, 1), (0, 0, 1), 0, 0, 0.1)
    session.publish_target_sample()
    target = trajectory.poses[-1]
    assert target.x == pytest.approx(-0.27)
    np.testing.assert_allclose(quat_to_matrix(target.quaternion), rz(0.2), atol=1e-14)
    session.begin_xy_drag("front", 500, 500)
    session.rotate_tool_frame(0.1, 0, 0)
    session.publish_target_sample()
    np.testing.assert_allclose(quat_to_matrix(trajectory.poses[-1].quaternion), rx(0.1), atol=1e-14)


@pytest.mark.parametrize("axis,angle", [((0, 0, 0), 0.1), ((1, 0, 0), float("nan")), ((float("inf"), 0, 0), 0.1)])
def test_invalid_hybrid_input_does_not_change_or_publish_target(axis, angle):
    actual = Pose3D(-0.3, 0, 0.3, 0, 0, 0, 1, "base", 1)
    session, trajectory = teleop_session(actual, calibrated_mapping())
    assert not session.rotate_hybrid((0, 0, 0, 1), axis, 0, 0, angle).accepted
    assert session.publish_target_sample() is None
    assert trajectory.poses == []
