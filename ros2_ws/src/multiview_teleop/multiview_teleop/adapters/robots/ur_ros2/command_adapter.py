from __future__ import annotations

from collections.abc import Callable

from ....domain.command import CommandResult
from ....domain.pose import Pose3D


class UrRobotCommandAdapter:
    def __init__(self, runtime: object) -> None:
        self._runtime = runtime

    def publish_target_pose(
        self, pose: Pose3D, input_sequence_id: int
    ) -> CommandResult:
        return self._runtime.publish_target_pose(pose, input_sequence_id)

    def hold(self) -> CommandResult:
        return self._runtime.hold()

    def set_speed_scale(self, scale: float) -> CommandResult:
        return self._runtime.set_speed_scale(scale)

    def close_gripper(self) -> CommandResult:
        return self._runtime.close_gripper()

    def open_gripper(self) -> CommandResult:
        return self._runtime.open_gripper()

    def register_result_callback(
        self, callback: Callable[[CommandResult], None]
    ) -> None:
        self._runtime.register_command_result_callback(callback)
