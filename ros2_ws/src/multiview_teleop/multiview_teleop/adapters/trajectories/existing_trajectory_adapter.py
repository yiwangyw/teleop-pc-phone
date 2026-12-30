from __future__ import annotations

import logging
import threading
from collections.abc import Callable

from ...domain.command import CommandResult
from ...domain.pose import Pose3D
from ...ports.robot_command_port import RobotCommandPort

_LOG = logging.getLogger(__name__)


class ExistingTrajectoryAdapter:
    """Publish fixed-clock GUI samples with a monotonic input sequence ID.

    The rolling Cartesian reference generator lives downstream in the UR runtime.
    This adapter intentionally contains no second trajectory buffer.
    """

    def __init__(self, command_port: RobotCommandPort) -> None:
        self._command_port = command_port
        self._sequence_id = 0
        self._callbacks: list[Callable[[CommandResult], None]] = []
        self._lock = threading.RLock()
        self._running = True

    def begin_new_input_sequence(self) -> None:
        with self._lock:
            if not self._running:
                return
            self._sequence_id += 1

    def submit_target_pose(self, pose: Pose3D) -> CommandResult:
        with self._lock:
            if not self._running:
                return CommandResult.rejected("trajectory_stopped", "publisher is shut down")
            sequence_id = self._sequence_id
        result = self._command_port.publish_target_pose(pose, sequence_id)
        self._notify(result)
        return result

    def clear_pending_commands(self) -> CommandResult:
        return CommandResult.accepted_result(
            "pending_cleared", "unpublished GUI target removed"
        )

    def register_result_callback(self, callback: Callable[[CommandResult], None]) -> None:
        with self._lock:
            self._callbacks.append(callback)

    def shutdown(self) -> None:
        with self._lock:
            self._running = False

    def _notify(self, result: CommandResult) -> None:
        with self._lock:
            callbacks = tuple(self._callbacks)
        for callback in callbacks:
            try:
                callback(result)
            except Exception:
                _LOG.exception("trajectory result callback failed")
