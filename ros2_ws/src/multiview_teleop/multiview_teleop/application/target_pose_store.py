from __future__ import annotations

import threading

from ..domain.pose import Pose3D


class TargetPoseStore:
    """The sole owner of the commanded Cartesian target pose."""

    def __init__(self, base_frame: str) -> None:
        self._base_frame = base_frame
        self._pose: Pose3D | None = None
        self._lock = threading.RLock()

    def get(self) -> Pose3D | None:
        with self._lock:
            return self._pose

    def set(self, pose: Pose3D) -> None:
        if pose.frame_id != self._base_frame:
            raise ValueError(
                f"target pose frame {pose.frame_id!r} does not match {self._base_frame!r}"
            )
        with self._lock:
            self._pose = pose

    def clear(self) -> None:
        with self._lock:
            self._pose = None
