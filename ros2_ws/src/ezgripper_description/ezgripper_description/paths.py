"""Resolve paths for source and colcon installations inside the checkout."""

import os
from pathlib import Path


def project_root() -> Path:
    override = os.getenv("TELEOP_ROOT")
    if override:
        return Path(override).expanduser().resolve()
    for parent in Path(__file__).resolve().parents:
        if parent.name == "ros2_ws":
            return parent.parent
    raise RuntimeError("Set TELEOP_ROOT to the checkout containing ros2_ws")


def project_path(value: str) -> Path:
    """Expand a project-relative path without changing ordinary relative paths."""
    if value.startswith("project://"):
        return project_root() / value.removeprefix("project://")
    return Path(value).expanduser()
