from __future__ import annotations

import math
from dataclasses import dataclass

from ...domain.pose import Pose3D, quaternion_to_rpy


@dataclass(frozen=True, slots=True)
class PoseViewModel:
    x: str
    y: str
    z: str
    roll: str
    pitch: str
    yaw: str

    @classmethod
    def from_pose(cls, pose: Pose3D | None) -> "PoseViewModel":
        if pose is None:
            return cls(*(("—",) * 6))
        roll, pitch, yaw = quaternion_to_rpy(pose.quaternion)
        return cls(
            x=f"{pose.x:+.3f}",
            y=f"{pose.y:+.3f}",
            z=f"{pose.z:+.3f}",
            roll=f"{math.degrees(roll):+.1f}°",
            pitch=f"{math.degrees(pitch):+.1f}°",
            yaw=f"{math.degrees(yaw):+.1f}°",
        )

    def compact_text(self) -> str:
        return (
            f"x {self.x}  y {self.y}  z {self.z}  |  "
            f"R {self.roll}  P {self.pitch}  Y {self.yaw}"
        )
