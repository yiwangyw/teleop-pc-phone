from __future__ import annotations

from collections.abc import Callable
from typing import Protocol

from ..domain.command import CommandResult
from ..domain.pose import Pose3D


class RobotCommandPort(Protocol):
    def publish_target_pose(
        self, pose: Pose3D, input_sequence_id: int
    ) -> CommandResult: ...

    def hold(self) -> CommandResult: ...

    def set_speed_scale(self, scale: float) -> CommandResult: ...

    def close_gripper(self) -> CommandResult: ...

    def open_gripper(self) -> CommandResult: ...

    def register_result_callback(
        self, callback: Callable[[CommandResult], None]
    ) -> None: ...
