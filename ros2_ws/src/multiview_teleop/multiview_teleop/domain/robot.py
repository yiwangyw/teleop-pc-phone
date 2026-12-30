from __future__ import annotations

import math
from dataclasses import dataclass

from .joint import JointDescriptor
from .pose import Pose3D


@dataclass(frozen=True, slots=True)
class RobotCapabilities:
    target_pose_command: bool
    hold: bool
    clear_pending_commands: bool
    speed_scale: bool
    joint_telemetry: bool


@dataclass(frozen=True, slots=True)
class WorkspaceLimits:
    x_min: float
    x_max: float
    y_min: float
    y_max: float
    z_min: float
    z_max: float

    def __post_init__(self) -> None:
        values = (
            self.x_min,
            self.x_max,
            self.y_min,
            self.y_max,
            self.z_min,
            self.z_max,
        )
        if not all(math.isfinite(value) for value in values):
            raise ValueError("workspace limits must be finite")
        if not (
            self.x_min < self.x_max
            and self.y_min < self.y_max
            and self.z_min < self.z_max
        ):
            raise ValueError("workspace limits must be ordered")

    def contains(self, x: float, y: float, z: float) -> bool:
        return (
            self.x_min <= x <= self.x_max
            and self.y_min <= y <= self.y_max
            and self.z_min <= z <= self.z_max
        )

    def clamp_z(self, z: float) -> float:
        return min(self.z_max, max(self.z_min, float(z)))


@dataclass(frozen=True, slots=True)
class RobotDescriptor:
    robot_id: str
    display_name: str
    backend_name: str
    base_frame: str
    tool_frame: str
    joints: tuple[JointDescriptor, ...]
    capabilities: RobotCapabilities
    # None disables the additional Cartesian box, not robot/controller limits.
    workspace: WorkspaceLimits | None
    orientation_representation: str = "quaternion_xyzw"

    def __post_init__(self) -> None:
        required = (
            self.robot_id,
            self.display_name,
            self.backend_name,
            self.base_frame,
            self.tool_frame,
        )
        if not all(value.strip() for value in required):
            raise ValueError("robot descriptor identifiers and frames must not be empty")
        names = tuple(joint.name for joint in self.joints)
        if not names or len(set(names)) != len(names):
            raise ValueError("robot joint names must be non-empty and unique")
        if self.orientation_representation != "quaternion_xyzw":
            raise ValueError("internal orientation representation must be quaternion_xyzw")


@dataclass(frozen=True, slots=True)
class RobotState:
    actual_pose: Pose3D | None
    connected: bool
    enabled: bool
    moving: bool
    timestamp: float
