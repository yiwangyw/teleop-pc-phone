from __future__ import annotations

import threading
import time
from collections import deque
from dataclasses import dataclass

from ..domain.command import CommandResult
from ..domain.joint import JointSample
from ..domain.pose import Pose3D
from ..domain.robot import RobotState


@dataclass(frozen=True, slots=True)
class CameraStatus:
    camera_id: str
    connected: bool
    fps: float
    message: str = ""


@dataclass(frozen=True, slots=True)
class SystemSnapshot:
    camera_statuses: tuple[CameraStatus, ...]
    robot_state: RobotState | None
    actual_pose: Pose3D | None
    target_pose: Pose3D | None
    joint_sample: JointSample | None
    joint_update_rate_hz: float
    command_result: CommandResult | None
    teleop_enabled: bool
    interaction_mode: str
    front_pixel: tuple[float, float] | None

    @property
    def main_pixel(self) -> tuple[float, float] | None:
        return self.front_pixel


class SystemStateStore:
    """Thread-safe read model consumed by the presentation layer."""

    def __init__(self) -> None:
        self._lock = threading.RLock()
        self._camera_statuses: dict[str, CameraStatus] = {}
        self._robot_state: RobotState | None = None
        self._target_pose: Pose3D | None = None
        self._joint_sample: JointSample | None = None
        self._joint_arrivals: deque[float] = deque(maxlen=256)
        self._command_result: CommandResult | None = None
        self._teleop_enabled = False
        self._interaction_mode = "Idle"
        self._front_pixel: tuple[float, float] | None = None

    def update_camera_status(
        self, camera_id: str, connected: bool, fps: float, message: str = ""
    ) -> None:
        with self._lock:
            self._camera_statuses[camera_id] = CameraStatus(
                camera_id, bool(connected), max(0.0, float(fps)), str(message)
            )

    def update_robot_state(self, state: RobotState) -> None:
        with self._lock:
            self._robot_state = state

    def update_target_pose(self, pose: Pose3D | None) -> None:
        with self._lock:
            self._target_pose = pose

    def update_joint_sample(self, sample: JointSample) -> None:
        with self._lock:
            self._joint_sample = sample
            self._joint_arrivals.append(time.monotonic())

    def update_command_result(self, result: CommandResult) -> None:
        with self._lock:
            self._command_result = result

    def set_interaction(self, *, enabled: bool, mode: str) -> None:
        with self._lock:
            self._teleop_enabled = bool(enabled)
            self._interaction_mode = str(mode)

    def set_main_pixel(self, pixel: tuple[float, float] | None) -> None:
        with self._lock:
            self._front_pixel = pixel

    def set_front_pixel(self, pixel: tuple[float, float] | None) -> None:
        """Compatibility for callers with a fixed front control camera."""
        self.set_main_pixel(pixel)

    def snapshot(self) -> SystemSnapshot:
        with self._lock:
            rate = 0.0
            if len(self._joint_arrivals) >= 2:
                span = self._joint_arrivals[-1] - self._joint_arrivals[0]
                if span > 0.0:
                    rate = (len(self._joint_arrivals) - 1) / span
            robot_state = self._robot_state
            joint_available = robot_state is not None and robot_state.connected
            return SystemSnapshot(
                camera_statuses=tuple(
                    self._camera_statuses[key] for key in sorted(self._camera_statuses)
                ),
                robot_state=robot_state,
                actual_pose=None if robot_state is None else robot_state.actual_pose,
                target_pose=self._target_pose,
                joint_sample=self._joint_sample if joint_available else None,
                joint_update_rate_hz=rate if joint_available else 0.0,
                command_result=self._command_result,
                teleop_enabled=self._teleop_enabled,
                interaction_mode=self._interaction_mode,
                front_pixel=self._front_pixel,
            )
