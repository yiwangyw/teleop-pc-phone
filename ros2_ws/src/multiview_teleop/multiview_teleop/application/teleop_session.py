from __future__ import annotations

import logging
import math
import threading
import time

from ..domain.command import CommandResult
from ..domain.errors import MappingError
from ..domain.pose import (
    Pose3D, multiply_quaternions, quaternion_from_rpy,
    quaternion_from_axis_angle, quaternion_inverse,
)
from ..domain.robot import RobotDescriptor, RobotState
from ..ports.pose_mapping_port import PoseMappingPort
from ..ports.robot_command_port import RobotCommandPort
from ..ports.robot_state_port import RobotStatePort
from ..ports.trajectory_port import TrajectoryPort
from .system_state_store import SystemStateStore
from .target_pose_store import TargetPoseStore


_MIN_CAMERA_DEPTH_M = 1e-6


class TeleopSession:
    """Robot-independent coordinator for all operator target-pose changes."""

    def __init__(
        self,
        state_port: RobotStatePort,
        command_port: RobotCommandPort,
        trajectory_port: TrajectoryPort,
        mapping_port: PoseMappingPort,
        target_store: TargetPoseStore,
        system_store: SystemStateStore,
        descriptor: RobotDescriptor,
    ) -> None:
        self._state_port = state_port
        self._command_port = command_port
        self._trajectory_port = trajectory_port
        self._mapping_port = mapping_port
        self._target_store = target_store
        self._system_store = system_store
        self._descriptor = descriptor
        self._enabled = False
        self._accepting_input = True
        self._mode = "Idle"
        self._target_dirty = False
        self._target_revision = 0
        self._drag_camera_id: str | None = None
        self._lock = threading.RLock()
        self._logger = logging.getLogger(__name__)
        state_port.register_robot_state_callback(self._on_robot_state)
        state_port.register_joint_state_callback(system_store.update_joint_sample)
        trajectory_port.register_result_callback(system_store.update_command_result)
        command_port.register_result_callback(system_store.update_command_result)

    @property
    def enabled(self) -> bool:
        with self._lock:
            return self._enabled

    @property
    def mode(self) -> str:
        with self._lock:
            return self._mode

    def set_enabled(self, enabled: bool) -> CommandResult:
        with self._lock:
            if enabled:
                if not self._descriptor.capabilities.target_pose_command:
                    return self._result(
                        False, "unsupported", "target-pose teleoperation is not supported"
                    )
                if not self._accepting_input:
                    return self._result(False, "disabled", "application is shutting down")
                state = self._state_port.get_latest_robot_state()
                if state is None or state.actual_pose is None or not state.connected:
                    return self._result(
                        False,
                        "robot_unavailable",
                        "a connected robot with a valid current pose is required",
                    )
                self._target_store.set(state.actual_pose)
                self._system_store.update_target_pose(state.actual_pose)
                self._target_dirty = False
                self._clear_drag_state()
                self._enabled = True
                self._mode = "Ready"
                self._system_store.set_interaction(enabled=True, mode=self._mode)
                return self._result(True, "teleop_enabled", "target initialized from robot")

            self._enabled = False
            self._mode = "Idle"
            self._target_dirty = False
            self._clear_drag_state()
            self._system_store.set_interaction(enabled=False, mode=self._mode)
        self._trajectory_port.clear_pending_commands()
        if self._descriptor.capabilities.hold:
            return self._record(self._command_port.hold())
        return self._result(True, "teleop_disabled", "")

    def reset_for_view_change(self) -> CommandResult:
        """Discard old view intent and reanchor without publishing robot motion."""
        with self._lock:
            self._target_dirty = False
            self._target_revision += 1
            self._clear_drag_state()
            self._mode = "Ready" if self._enabled else "Idle"
            self._system_store.set_interaction(enabled=self._enabled, mode=self._mode)
            if self._enabled:
                result = self.clear_pending_commands()
                if not result.accepted:
                    return result
                state = self._state_port.get_latest_robot_state()
                if state is None or state.actual_pose is None or not state.connected:
                    return self._result(False, "robot_unavailable", "current robot pose is invalid")
                self._target_store.set(state.actual_pose)
                self._system_store.update_target_pose(state.actual_pose)
                # Wheel input has no explicit gesture start, so it also needs
                # a fresh sequence if it is the first input in the new view.
                self._trajectory_port.begin_new_input_sequence()
            return self._result(True, "view_input_reset", "")

    def begin_xy_drag(
        self, camera_id: str, u: float, v: float, *, preserve_target_orientation: bool = False
    ) -> CommandResult:
        with self._lock:
            if not self._enabled or not self._accepting_input:
                return self._result(False, "input_disabled", "teleoperation is not enabled")
            state = self._state_port.get_latest_robot_state()
            if state is None or state.actual_pose is None or not state.connected:
                return self._result(False, "robot_unavailable", "current robot pose is invalid")
            try:
                self._mapping_port.pixel_to_normalized(camera_id, u, v)
                camera_point = self._mapping_port.base_point_to_camera(
                    camera_id,
                    (state.actual_pose.x, state.actual_pose.y, state.actual_pose.z),
                )
            except (MappingError, ValueError, RuntimeError) as exc:
                self._logger.warning("drag start rejected: %s", exc)
                return self._result(False, "mapping_rejected", str(exc))
            if camera_point[2] <= _MIN_CAMERA_DEPTH_M:
                return self._result(
                    False,
                    "mapping_rejected",
                    f"current robot target is behind camera {camera_id}",
                )
            anchor = state.actual_pose
            previous_target = self._target_store.get()
            if preserve_target_orientation and previous_target is not None:
                anchor = anchor.with_quaternion(previous_target.quaternion)
            self._target_store.set(anchor)
            self._system_store.update_target_pose(anchor)
            self._trajectory_port.begin_new_input_sequence()
            self._target_revision += 1
            self._target_dirty = True
            self._drag_camera_id = camera_id
            self._mode = "XY Drag"
            self._system_store.set_interaction(enabled=True, mode=self._mode)
            return self._result(True, "input_sequence_started", "")

    def update_xy(self, camera_id: str, u: float, v: float) -> CommandResult:
        with self._lock:
            target = self._input_target("XY Drag")
            if target is None:
                return self._result(False, "input_disabled", "XY drag is not active")
            if camera_id != self._drag_camera_id:
                return self._result(
                    False, "mapping_rejected", "drag camera does not match drag start"
                )
            try:
                normalized = self._mapping_port.pixel_to_normalized(camera_id, u, v)
                camera_point = self._mapping_port.base_point_to_camera(
                    camera_id, (target.x, target.y, target.z)
                )
                depth = camera_point[2]
                if depth <= _MIN_CAMERA_DEPTH_M:
                    raise MappingError(f"current robot target is behind camera {camera_id}")
                x, y, z = self._mapping_port.camera_point_to_base(
                    camera_id,
                    (
                        depth * normalized[0],
                        depth * normalized[1],
                        depth,
                    ),
                )
            except (MappingError, ValueError, RuntimeError) as exc:
                self._logger.warning("pixel mapping rejected: %s", exc)
                return self._result(False, "mapping_rejected", str(exc))
            workspace = self._descriptor.workspace
            if workspace is not None and not workspace.contains(x, y, z):
                return self._result(
                    False,
                    "workspace_rejected",
                    f"mapped target ({x:.3f}, {y:.3f}, {z:.3f}) is outside workspace",
                )
            candidate = target.with_position(x=x, y=y, z=z, timestamp=time.time())
            return self._commit_target(candidate)

    def end_xy_drag(self) -> None:
        with self._lock:
            if self._mode == "XY Drag":
                self._mode = "Ready" if self._enabled else "Idle"
                self._clear_drag_state()
                self._system_store.set_interaction(enabled=self._enabled, mode=self._mode)

    def adjust_depth(
        self,
        camera_id: str,
        wheel_steps: float,
        depth_step_m: float,
    ) -> CommandResult:
        with self._lock:
            target = self._input_target()
            if target is None:
                return self._result(False, "input_disabled", "teleoperation is not enabled")
            if not math.isfinite(wheel_steps) or not math.isfinite(depth_step_m):
                return self._result(False, "invalid_input", "wheel input is non-finite")
            if depth_step_m <= 0.0:
                return self._result(False, "invalid_input", "depth step must be positive")
            try:
                camera_point = self._mapping_port.base_point_to_camera(
                    camera_id, (target.x, target.y, target.z)
                )
                requested_depth = camera_point[2] + wheel_steps * depth_step_m
                if requested_depth <= _MIN_CAMERA_DEPTH_M:
                    raise MappingError(f"requested target is behind camera {camera_id}")
                minimum_depth, maximum_depth = self._camera_depth_limits(
                    camera_id, camera_point[0], camera_point[1]
                )
                depth = min(maximum_depth, max(minimum_depth, requested_depth))
                if depth != requested_depth:
                    # Stay on the feasible side of a floating-point boundary.
                    depth = math.nextafter(depth, camera_point[2])
                x, y, z = self._mapping_port.camera_point_to_base(
                    camera_id, (camera_point[0], camera_point[1], depth)
                )
            except (MappingError, ValueError, RuntimeError) as exc:
                self._logger.warning("camera depth mapping rejected: %s", exc)
                return self._result(False, "mapping_rejected", str(exc))
            workspace = self._descriptor.workspace
            if workspace is not None and not workspace.contains(x, y, z):
                return self._result(
                    False,
                    "workspace_rejected",
                    f"mapped target ({x:.3f}, {y:.3f}, {z:.3f}) is outside workspace",
                )
            candidate = target.with_position(x=x, y=y, z=z, timestamp=time.time())
            return self._commit_target(candidate)

    def rotate_tool_frame(
        self, roll_increment: float, pitch_increment: float, yaw_increment: float
    ) -> CommandResult:
        """Apply intrinsic XYZ increments in the local/tool frame.

        Right multiplication (q_target * q_increment) keeps one documented
        rotation convention for every keyboard path.
        """

        with self._lock:
            target = self._input_target()
            if target is None:
                return self._result(False, "input_disabled", "teleoperation is not enabled")
            delta = quaternion_from_rpy(roll_increment, pitch_increment, yaw_increment)
            orientation = multiply_quaternions(target.quaternion, delta)
            candidate = target.with_quaternion(orientation, timestamp=time.time())
            return self._commit_target(candidate)

    def begin_rotation(self) -> CommandResult:
        """Start a rotation gesture with a fresh downstream IK sequence."""

        return self.begin_input_sequence()

    def rotate_hybrid(
        self, view_quaternion: tuple[float, float, float, float],
        roll_axis: tuple[float, float, float],
        pitch_increment: float, yaw_increment: float, roll_increment: float,
    ) -> CommandResult:
        """Rotate around fixed view X/Y and TCP-local approach, at the target TCP."""

        with self._lock:
            target = self._input_target()
            if target is None:
                return self._result(False, "input_disabled", "teleoperation is not enabled")
            try:
                view_delta = multiply_quaternions(
                    quaternion_from_axis_angle((0.0, 1.0, 0.0), yaw_increment),
                    quaternion_from_axis_angle((1.0, 0.0, 0.0), pitch_increment),
                )
                base_delta = multiply_quaternions(
                    multiply_quaternions(view_quaternion, view_delta),
                    quaternion_inverse(view_quaternion),
                )
                orientation = multiply_quaternions(
                    multiply_quaternions(base_delta, target.quaternion),
                    quaternion_from_axis_angle(roll_axis, roll_increment),
                )
            except (TypeError, ValueError) as exc:
                return self._result(False, "invalid_input", str(exc))
            if pitch_increment == yaw_increment == roll_increment == 0.0:
                return self._result(True, "no_rotation", "")
            return self._commit_target(target.with_quaternion(orientation, timestamp=time.time()))

    def begin_input_sequence(self) -> CommandResult:
        """Interrupt the previous Cartesian reference for a new input gesture."""

        with self._lock:
            if self._input_target() is None:
                return self._result(
                    False, "input_disabled", "teleoperation is not enabled"
                )
            self._trajectory_port.begin_new_input_sequence()
            return self._result(True, "input_sequence_started", "")

    def publish_target_sample(self) -> CommandResult | None:
        """Publish one changed complete target on the GUI's fixed-rate tick."""

        with self._lock:
            if (
                not self._enabled
                or not self._accepting_input
                or not self._target_dirty
            ):
                return None
            target = self._target_store.get()
            if target is None:
                return None
            revision = self._target_revision
            sampled = Pose3D(
                x=target.x,
                y=target.y,
                z=target.z,
                qx=target.qx,
                qy=target.qy,
                qz=target.qz,
                qw=target.qw,
                frame_id=target.frame_id,
                timestamp=time.time(),
            )
            self._target_dirty = False
        result = self._trajectory_port.submit_target_pose(sampled)
        if not result.accepted:
            with self._lock:
                if revision == self._target_revision:
                    self._target_dirty = True
        return self._record(result)

    def hold(self) -> CommandResult:
        if not self._descriptor.capabilities.hold:
            return self._result(False, "unsupported", "hold is not supported")
        with self._lock:
            self._target_dirty = False
        self._trajectory_port.clear_pending_commands()
        return self._record(self._command_port.hold())

    def clear_pending_commands(self) -> CommandResult:
        if not self._descriptor.capabilities.clear_pending_commands:
            return self._result(False, "unsupported", "queue clearing is not supported")
        with self._lock:
            self._target_dirty = False
        result = self._trajectory_port.clear_pending_commands()
        if not result.accepted or not self._descriptor.capabilities.hold:
            return self._record(result)
        return self._record(self._command_port.hold())

    def set_speed_scale(self, scale: float) -> CommandResult:
        if not self._descriptor.capabilities.speed_scale:
            return self._result(False, "unsupported", "speed scaling is not supported")
        return self._record(self._command_port.set_speed_scale(scale))

    def close_gripper(self) -> CommandResult:
        with self._lock:
            if not self._accepting_input:
                return self._result(False, "disabled", "application is shutting down")
        return self._record(self._command_port.close_gripper())

    def open_gripper(self) -> CommandResult:
        with self._lock:
            if not self._accepting_input:
                return self._result(False, "disabled", "application is shutting down")
        return self._record(self._command_port.open_gripper())

    def stop_accepting_input(self) -> None:
        with self._lock:
            self._accepting_input = False
        self.set_enabled(False)

    def _input_target(self, required_mode: str | None = None) -> Pose3D | None:
        if not self._enabled or not self._accepting_input:
            return None
        if required_mode is not None and self._mode != required_mode:
            return None
        return self._target_store.get()

    def _commit_target(self, pose: Pose3D) -> CommandResult:
        self._target_store.set(pose)
        self._system_store.update_target_pose(pose)
        self._target_revision += 1
        self._target_dirty = True
        return self._result(True, "target_updated", "awaiting fixed-rate sample")

    def _camera_depth_limits(
        self, camera_id: str, camera_x: float, camera_y: float
    ) -> tuple[float, float]:
        workspace = self._descriptor.workspace
        if workspace is None:
            return _MIN_CAMERA_DEPTH_M, math.inf
        base_at_zero = self._mapping_port.camera_point_to_base(
            camera_id, (camera_x, camera_y, 0.0)
        )
        base_at_one = self._mapping_port.camera_point_to_base(
            camera_id, (camera_x, camera_y, 1.0)
        )
        direction = tuple(
            at_one - at_zero
            for at_zero, at_one in zip(base_at_zero, base_at_one, strict=True)
        )
        bounds = (
            (workspace.x_min, workspace.x_max),
            (workspace.y_min, workspace.y_max),
            (workspace.z_min, workspace.z_max),
        )
        minimum_depth = _MIN_CAMERA_DEPTH_M
        maximum_depth = math.inf
        for offset, component, (lower, upper) in zip(
            base_at_zero, direction, bounds, strict=True
        ):
            if abs(component) <= 1e-12:
                if not lower <= offset <= upper:
                    raise MappingError(
                        "camera depth axis does not intersect the robot workspace"
                    )
                continue
            first = (lower - offset) / component
            second = (upper - offset) / component
            minimum_depth = max(minimum_depth, min(first, second))
            maximum_depth = min(maximum_depth, max(first, second))
        if minimum_depth > maximum_depth:
            raise MappingError("camera depth axis does not intersect the robot workspace")
        return minimum_depth, maximum_depth

    def _clear_drag_state(self) -> None:
        self._drag_camera_id = None

    def _on_robot_state(self, state: RobotState) -> None:
        self._system_store.update_robot_state(state)
        clear_pending = False
        if self.enabled and not state.connected:
            with self._lock:
                self._enabled = False
                self._mode = "Robot Disconnected"
                self._target_dirty = False
                self._clear_drag_state()
                self._system_store.set_interaction(enabled=False, mode=self._mode)
                clear_pending = True
        if clear_pending:
            self._trajectory_port.clear_pending_commands()

    def _record(self, result: CommandResult) -> CommandResult:
        self._system_store.update_command_result(result)
        return result

    def _result(self, accepted: bool, status: str, message: str) -> CommandResult:
        result = CommandResult(accepted, status, message, time.time())
        return self._record(result)
