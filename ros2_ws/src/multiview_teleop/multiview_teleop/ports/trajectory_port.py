from __future__ import annotations

from collections.abc import Callable
from typing import Protocol

from ..domain.command import CommandResult
from ..domain.pose import Pose3D


class TrajectoryPort(Protocol):
    def begin_new_input_sequence(self) -> None: ...

    def submit_target_pose(self, pose: Pose3D) -> CommandResult: ...

    def clear_pending_commands(self) -> CommandResult: ...

    def register_result_callback(self, callback: Callable[[CommandResult], None]) -> None: ...

    def shutdown(self) -> None: ...
