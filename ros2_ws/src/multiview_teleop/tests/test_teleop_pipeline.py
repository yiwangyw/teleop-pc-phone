from __future__ import annotations

import time
from dataclasses import replace
from pathlib import Path

import numpy as np
import pytest

from multiview_teleop.adapters.mappings.existing_mapping_adapter import (
    ExistingMappingAdapter,
    MappingCalibration,
)
from multiview_teleop.adapters.trajectories.existing_trajectory_adapter import (
    ExistingTrajectoryAdapter,
)
from multiview_teleop.application.system_state_store import SystemStateStore
from multiview_teleop.application.target_pose_store import TargetPoseStore
from multiview_teleop.application.teleop_session import TeleopSession
from multiview_teleop.bootstrap.config_loader import load_configuration
from multiview_teleop.domain.command import CommandResult
from multiview_teleop.domain.pose import Pose3D
from multiview_teleop.domain.robot import RobotState


PACKAGE_ROOT = Path(__file__).resolve().parents[1]
ALIGNED_CAMERA_TO_BASE = np.array(
    [
        [1.0, 0.0, 0.0, -0.30],
        [0.0, 1.0, 0.0, 0.0],
        [0.0, 0.0, 1.0, 0.0],
        [0.0, 0.0, 0.0, 1.0],
    ]
)


class FakeStatePort:
    def __init__(self, pose: Pose3D) -> None:
        self.state = RobotState(pose, True, True, False, time.time())
        self.robot_callbacks = []
        self.joint_callbacks = []

    def get_latest_robot_state(self):
        return self.state

    def register_robot_state_callback(self, callback) -> None:
        self.robot_callbacks.append(callback)

    def register_joint_state_callback(self, callback) -> None:
        self.joint_callbacks.append(callback)


class FakeCommandPort:
    def __init__(self) -> None:
        self.hold_count = 0
        self.callbacks = []
        self.samples = []

    def register_result_callback(self, callback) -> None:
        self.callbacks.append(callback)

    def hold(self):
        self.hold_count += 1
        return CommandResult.accepted_result("hold_requested")

    def set_speed_scale(self, scale):
        return CommandResult.accepted_result("speed", str(scale))

    def close_gripper(self):
        return CommandResult.accepted_result("gripper_close_requested")

    def open_gripper(self):
        return CommandResult.accepted_result("gripper_open_requested")

    def publish_target_pose(self, pose, input_sequence_id):
        self.samples.append((pose, input_sequence_id))
        return CommandResult.accepted_result("sent")


class FakeTrajectoryPort:
    def __init__(self) -> None:
        self.poses = []
        self.generations = 0
        self.clear_count = 0
        self.callbacks = []

    def register_result_callback(self, callback) -> None:
        self.callbacks.append(callback)

    def begin_new_input_sequence(self) -> None:
        self.generations += 1

    def submit_target_pose(self, pose):
        self.poses.append(pose)
        return CommandResult.accepted_result("queued")

    def clear_pending_commands(self):
        self.clear_count += 1
        return CommandResult.accepted_result("pending_cleared")


class FakeMappingPort:
    def pixel_to_normalized(self, camera_id, u, v):
        assert camera_id == "front"
        return (u - 1800.0) / 1000.0, (v - 500.0) / 1000.0

    def base_point_to_camera(self, camera_id, point):
        assert camera_id == "front"
        return point

    def camera_point_to_base(self, camera_id, point):
        assert camera_id == "front"
        return point


def calibrated_mapping(camera_to_base: np.ndarray | None = None):
    return ExistingMappingAdapter(
        {
            "front": MappingCalibration(
                "front",
                2000,
                1000,
                np.array(
                    [
                        [1000.0, 0.0, 500.0],
                        [0.0, 1000.0, 500.0],
                        [0.0, 0.0, 1.0],
                    ]
                ),
                np.zeros((1, 5)),
                ALIGNED_CAMERA_TO_BASE
                if camera_to_base is None
                else camera_to_base,
            )
        }
    )


def teleop_session(actual: Pose3D, mapping, *, workspace_enabled: bool = True):
    config = load_configuration(PACKAGE_ROOT / "config" / "application.yaml")
    descriptor = config.robot if workspace_enabled else replace(config.robot, workspace=None)
    trajectory = FakeTrajectoryPort()
    session = TeleopSession(
        FakeStatePort(actual),
        FakeCommandPort(),
        trajectory,
        mapping,
        TargetPoseStore("base"),
        SystemStateStore(),
        descriptor,
    )
    assert session.set_enabled(True).accepted
    return session, trajectory


def test_photo_mapping_produces_complete_cartesian_pose_for_trajectory() -> None:
    config = load_configuration(PACKAGE_ROOT / "config" / "application.yaml")
    actual = Pose3D(
        -0.30,
        0.0,
        0.30,
        0.1,
        -0.2,
        0.3,
        0.9,
        "base",
        time.time(),
    )
    state = FakeStatePort(actual)
    command = FakeCommandPort()
    trajectory = FakeTrajectoryPort()
    session = TeleopSession(
        state,
        command,
        trajectory,
        FakeMappingPort(),
        TargetPoseStore("base"),
        SystemStateStore(),
        config.robot,
    )

    assert session.set_enabled(True).accepted
    assert session.begin_xy_drag("front", 800.0, 500.0).accepted
    assert session.update_xy("front", 900.0, 500.0).accepted
    assert trajectory.poses == []
    assert session.publish_target_sample() is not None

    target = trajectory.poses[-1]
    assert (target.x, target.y, target.z) == pytest.approx((-0.27, 0.0, 0.30))
    assert target.quaternion == pytest.approx(actual.quaternion)
    assert target.frame_id == "base"

    assert session.publish_target_sample() is None


def test_fixed_tick_collapses_irregular_updates_to_latest_complete_pose() -> None:
    config = load_configuration(PACKAGE_ROOT / "config" / "application.yaml")
    actual = Pose3D(-0.30, 0.0, 0.30, 0.0, 0.0, 0.0, 1.0, "base", time.time())
    state = FakeStatePort(actual)
    trajectory = FakeTrajectoryPort()
    session = TeleopSession(
        state,
        FakeCommandPort(),
        trajectory,
        FakeMappingPort(),
        TargetPoseStore("base"),
        SystemStateStore(),
        config.robot,
    )

    assert session.set_enabled(True).accepted
    assert session.begin_xy_drag("front", 800.0, 500.0).accepted
    assert session.update_xy("front", 900.0, 500.0).accepted
    assert session.adjust_depth("front", 2.0, 0.005).accepted

    assert session.publish_target_sample() is not None
    assert len(trajectory.poses) == 1
    sample = trajectory.poses[0]
    assert (sample.x, sample.y, sample.z) == pytest.approx((-0.27, 0.0, 0.31))
    assert sample.quaternion == pytest.approx(actual.quaternion)


def test_rotation_gesture_starts_fresh_sequence_before_publishing_target() -> None:
    actual = Pose3D(-0.30, 0.0, 0.30, 0.0, 0.0, 0.0, 1.0, "base", time.time())
    session, trajectory = teleop_session(actual, calibrated_mapping())

    assert session.begin_rotation().accepted
    assert session.rotate_tool_frame(0.0, 0.0, 0.1).accepted
    assert session.publish_target_sample() is not None

    assert trajectory.generations == 1
    assert trajectory.poses[-1].quaternion != pytest.approx(actual.quaternion)


def test_generic_input_gesture_starts_fresh_sequence_for_depth_adapter() -> None:
    actual = Pose3D(-0.30, 0.0, 0.30, 0.0, 0.0, 0.0, 1.0, "base", time.time())
    session, trajectory = teleop_session(actual, calibrated_mapping())

    assert session.begin_input_sequence().accepted
    assert trajectory.generations == 1


def test_drag_maps_pixel_to_absolute_position_at_current_depth() -> None:
    actual = Pose3D(-0.20, 0.10, 0.30, 0.1, -0.2, 0.3, 0.9, "base", time.time())
    session, trajectory = teleop_session(actual, calibrated_mapping())

    assert session.begin_xy_drag("front", 500.0, 500.0).accepted
    assert session.update_xy("front", 500.0, 500.0).accepted
    assert session.publish_target_sample() is not None

    target = trajectory.poses[-1]
    assert (target.x, target.y, target.z) == pytest.approx((-0.30, 0.0, 0.30))
    assert target.quaternion == pytest.approx(actual.quaternion)


@pytest.mark.parametrize(
    ("camera_to_base", "expected_position"),
    [
        (ALIGNED_CAMERA_TO_BASE, (-0.27, -0.03, 0.30)),
        (
            np.array(
                [
                    [0.0, -1.0, 0.0, -0.30],
                    [1.0, 0.0, 0.0, 0.0],
                    [0.0, 0.0, 1.0, 0.0],
                    [0.0, 0.0, 0.0, 1.0],
                ]
            ),
            (-0.27, 0.03, 0.30),
        ),
    ],
)
def test_drag_follows_screen_right_and_up_for_rotated_camera(
    camera_to_base: np.ndarray, expected_position: tuple[float, float, float]
) -> None:
    actual = Pose3D(-0.30, 0.0, 0.30, 0.0, 0.0, 0.0, 1.0, "base", time.time())
    mapping = calibrated_mapping(camera_to_base)
    session, trajectory = teleop_session(actual, mapping)

    assert session.begin_xy_drag("front", 500.0, 500.0).accepted
    assert session.update_xy("front", 600.0, 400.0).accepted
    session.publish_target_sample()

    target = trajectory.poses[-1]
    assert (target.x, target.y, target.z) == pytest.approx(expected_position)
    camera_target = mapping.base_point_to_camera(
        "front", (target.x, target.y, target.z)
    )
    assert camera_target[0] / camera_target[2] == pytest.approx(0.1)
    assert camera_target[1] / camera_target[2] == pytest.approx(-0.1)


def test_drag_scale_uses_current_camera_depth() -> None:
    shallow = Pose3D(-0.30, 0.0, 0.20, 0.0, 0.0, 0.0, 1.0, "base", time.time())
    deep = shallow.with_position(z=0.40)
    shallow_session, shallow_trajectory = teleop_session(shallow, calibrated_mapping())
    deep_session, deep_trajectory = teleop_session(deep, calibrated_mapping())

    for session in (shallow_session, deep_session):
        assert session.begin_xy_drag("front", 500.0, 500.0).accepted
        assert session.update_xy("front", 600.0, 500.0).accepted
        session.publish_target_sample()

    shallow_delta = shallow_trajectory.poses[-1].x - shallow.x
    deep_delta = deep_trajectory.poses[-1].x - deep.x
    assert shallow_delta == pytest.approx(0.02)
    assert deep_delta == pytest.approx(0.04)


def test_recording_pipeline_receives_absolute_samples_in_order() -> None:
    actual = Pose3D(-0.20, 0.10, 0.30, 0.0, 0.0, 0.0, 1.0, "base", time.time())
    session, trajectory = teleop_session(actual, calibrated_mapping())

    assert session.begin_xy_drag("front", 500.0, 500.0).accepted
    assert session.update_xy("front", 500.0, 500.0).accepted
    assert session.publish_target_sample() is not None
    assert session.update_xy("front", 600.0, 500.0).accepted
    assert session.publish_target_sample() is not None

    assert [(pose.x, pose.y, pose.z) for pose in trajectory.poses] == pytest.approx(
        [(-0.30, 0.0, 0.30), (-0.27, 0.0, 0.30)]
    )
    assert trajectory.poses[0].timestamp < trajectory.poses[1].timestamp


def test_absolute_drag_rejects_outside_pixel_and_accepts_next_pixel() -> None:
    actual = Pose3D(-0.30, 0.0, 0.30, 0.0, 0.0, 0.0, 1.0, "base", time.time())
    session, trajectory = teleop_session(actual, calibrated_mapping())

    assert session.begin_xy_drag("front", 500.0, 500.0).accepted
    rejected = session.update_xy("front", 1800.0, 500.0)
    assert not rejected.accepted and rejected.status == "workspace_rejected"
    assert session.update_xy("front", 600.0, 500.0).accepted
    session.publish_target_sample()

    assert trajectory.poses[-1].x == pytest.approx(-0.27)


def test_wheel_changes_only_camera_depth_and_clamps_to_base_workspace() -> None:
    camera_to_base = np.array(
        [
            [0.0, 0.0, 1.0, -0.60],
            [0.0, 1.0, 0.0, 0.0],
            [-1.0, 0.0, 0.0, 0.30],
            [0.0, 0.0, 0.0, 1.0],
        ]
    )
    mapping = calibrated_mapping(camera_to_base)
    actual = Pose3D(-0.30, 0.0, 0.30, 0.1, -0.2, 0.3, 0.9, "base", time.time())
    session, trajectory = teleop_session(actual, mapping)
    camera_before = mapping.base_point_to_camera(
        "front", (actual.x, actual.y, actual.z)
    )

    assert session.adjust_depth("front", 100.0, 0.005).accepted
    session.publish_target_sample()

    target = trajectory.poses[-1]
    camera_after = mapping.base_point_to_camera(
        "front", (target.x, target.y, target.z)
    )
    assert camera_after[:2] == pytest.approx(camera_before[:2])
    assert camera_after[2] == pytest.approx(0.50)
    assert target.x == pytest.approx(-0.10)
    assert target.quaternion == pytest.approx(actual.quaternion)


def test_drag_can_cross_former_x_boundary_without_workspace() -> None:
    camera_to_base = ALIGNED_CAMERA_TO_BASE.copy()
    camera_to_base[0, 3] = -0.60
    actual = Pose3D(-0.60, 0.0, 0.30, 0.0, 0.0, 0.0, 1.0, "base", time.time())
    session, trajectory = teleop_session(
        actual, calibrated_mapping(camera_to_base), workspace_enabled=False
    )

    assert session.begin_xy_drag("front", 500.0, 500.0).accepted
    assert session.update_xy("front", 400.0, 500.0).accepted
    assert session.publish_target_sample().accepted
    target = trajectory.poses[-1]
    assert (target.x, target.y, target.z) == pytest.approx((-0.63, 0.0, 0.30))


def test_depth_can_move_when_optical_axis_misses_former_workspace() -> None:
    # X is already beyond the old box, and changing optical depth only changes Z.
    # The bounded path would reject even an inward depth adjustment here.
    actual = Pose3D(-0.65, 0.0, 0.30, 0.0, 0.0, 0.0, 1.0, "base", time.time())
    session, trajectory = teleop_session(
        actual, calibrated_mapping(), workspace_enabled=False
    )

    assert session.adjust_depth("front", 100.0, 0.005).accepted
    assert session.publish_target_sample().accepted
    target = trajectory.poses[-1]
    assert (target.x, target.y, target.z) == pytest.approx((-0.65, 0.0, 0.80))


@pytest.mark.parametrize("workspace_enabled", [True, False])
def test_wheel_rejects_nonpositive_camera_depth(workspace_enabled) -> None:
    actual = Pose3D(-0.30, 0.0, 0.01, 0.0, 0.0, 0.0, 1.0, "base", time.time())
    session, trajectory = teleop_session(
        actual, calibrated_mapping(), workspace_enabled=workspace_enabled
    )

    result = session.adjust_depth("front", -3.0, 0.005)

    assert not result.accepted
    assert result.status == "mapping_rejected"
    assert trajectory.poses == []


def test_clear_pending_also_interrupts_controller_motion() -> None:
    config = load_configuration(PACKAGE_ROOT / "config" / "application.yaml")
    actual = Pose3D(-0.30, 0.0, 0.30, 0.0, 0.0, 0.0, 1.0, "base", time.time())
    state = FakeStatePort(actual)
    command = FakeCommandPort()
    trajectory = FakeTrajectoryPort()
    session = TeleopSession(
        state,
        command,
        trajectory,
        FakeMappingPort(),
        TargetPoseStore("base"),
        SystemStateStore(),
        config.robot,
    )

    result = session.clear_pending_commands()

    assert result.accepted and result.status == "hold_requested"
    assert trajectory.clear_count == 1
    assert command.hold_count == 1


def test_target_publisher_changes_sequence_only_for_new_drag() -> None:
    command = FakeCommandPort()
    trajectory = ExistingTrajectoryAdapter(command)
    target = Pose3D(-0.3, 0.0, 0.3, 0.0, 0.0, 0.0, 1.0, "base", time.time())

    trajectory.begin_new_input_sequence()
    trajectory.submit_target_pose(target)
    trajectory.submit_target_pose(target)
    trajectory.begin_new_input_sequence()
    trajectory.submit_target_pose(target)

    assert [sequence for _pose, sequence in command.samples] == [1, 1, 2]
