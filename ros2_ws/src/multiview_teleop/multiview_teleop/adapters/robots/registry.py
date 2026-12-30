from __future__ import annotations

from typing import Any

from .ur_ros2.backend import create_ur_ros2_backend


def register_robot_adapters(registry: Any) -> None:
    registry.register("ur_ros2", create_ur_ros2_backend)
