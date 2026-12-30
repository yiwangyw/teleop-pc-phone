from __future__ import annotations

import math
from dataclasses import dataclass, replace
from typing import Iterable


def _finite(values: Iterable[float], label: str) -> tuple[float, ...]:
    result = tuple(float(value) for value in values)
    if not all(math.isfinite(value) for value in result):
        raise ValueError(f"{label} must contain only finite values")
    return result


def normalize_quaternion(
    quaternion: tuple[float, float, float, float],
) -> tuple[float, float, float, float]:
    x, y, z, w = _finite(quaternion, "quaternion")
    norm = math.sqrt(x * x + y * y + z * z + w * w)
    if norm <= 1e-12:
        raise ValueError("quaternion has zero length")
    return x / norm, y / norm, z / norm, w / norm


def multiply_quaternions(
    left: tuple[float, float, float, float],
    right: tuple[float, float, float, float],
) -> tuple[float, float, float, float]:
    """Hamilton product in xyzw: R(left * right) = R(left) @ R(right)."""

    lx, ly, lz, lw = normalize_quaternion(left)
    rx, ry, rz, rw = normalize_quaternion(right)
    return normalize_quaternion(
        (
            lw * rx + lx * rw + ly * rz - lz * ry,
            lw * ry - lx * rz + ly * rw + lz * rx,
            lw * rz + lx * ry - ly * rx + lz * rw,
            lw * rw - lx * rx - ly * ry - lz * rz,
        )
    )


def quaternion_inverse(
    quaternion: tuple[float, float, float, float],
) -> tuple[float, float, float, float]:
    x, y, z, w = normalize_quaternion(quaternion)
    return -x, -y, -z, w


def quaternion_from_axis_angle(
    axis: tuple[float, float, float], angle: float
) -> tuple[float, float, float, float]:
    x, y, z = _finite(axis, "axis")
    (angle,) = _finite((angle,), "angle")
    norm = math.hypot(x, y, z)
    if not math.isfinite(norm) or norm <= 1e-12:
        raise ValueError("rotation axis must have a finite nonzero length")
    scale = math.sin(angle / 2.0) / norm
    return x * scale, y * scale, z * scale, math.cos(angle / 2.0)


def quaternion_from_rpy(
    roll: float, pitch: float, yaw: float
) -> tuple[float, float, float, float]:
    """Build an xyzw quaternion from intrinsic XYZ roll, pitch, yaw."""

    roll, pitch, yaw = _finite((roll, pitch, yaw), "Euler angles")
    cr, sr = math.cos(roll / 2.0), math.sin(roll / 2.0)
    cp, sp = math.cos(pitch / 2.0), math.sin(pitch / 2.0)
    cy, sy = math.cos(yaw / 2.0), math.sin(yaw / 2.0)
    return normalize_quaternion(
        (
            sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy,
            cr * cp * cy + sr * sp * sy,
        )
    )


def quaternion_to_rpy(
    quaternion: tuple[float, float, float, float],
) -> tuple[float, float, float]:
    x, y, z, w = normalize_quaternion(quaternion)
    sinr_cosp = 2.0 * (w * x + y * z)
    cosr_cosp = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(sinr_cosp, cosr_cosp)

    sinp = 2.0 * (w * y - z * x)
    pitch = math.copysign(math.pi / 2.0, sinp) if abs(sinp) >= 1.0 else math.asin(sinp)

    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    yaw = math.atan2(siny_cosp, cosy_cosp)
    return roll, pitch, yaw


@dataclass(frozen=True, slots=True)
class Pose3D:
    x: float
    y: float
    z: float
    qx: float
    qy: float
    qz: float
    qw: float
    frame_id: str
    timestamp: float

    def __post_init__(self) -> None:
        x, y, z, timestamp = _finite(
            (self.x, self.y, self.z, self.timestamp), "pose components"
        )
        quaternion = normalize_quaternion((self.qx, self.qy, self.qz, self.qw))
        if not str(self.frame_id).strip():
            raise ValueError("pose frame_id must not be empty")
        object.__setattr__(self, "x", x)
        object.__setattr__(self, "y", y)
        object.__setattr__(self, "z", z)
        object.__setattr__(self, "timestamp", timestamp)
        object.__setattr__(self, "qx", quaternion[0])
        object.__setattr__(self, "qy", quaternion[1])
        object.__setattr__(self, "qz", quaternion[2])
        object.__setattr__(self, "qw", quaternion[3])

    @property
    def quaternion(self) -> tuple[float, float, float, float]:
        return self.qx, self.qy, self.qz, self.qw

    def with_position(
        self, *, x: float | None = None, y: float | None = None, z: float | None = None,
        timestamp: float | None = None,
    ) -> "Pose3D":
        return replace(
            self,
            x=self.x if x is None else x,
            y=self.y if y is None else y,
            z=self.z if z is None else z,
            timestamp=self.timestamp if timestamp is None else timestamp,
        )

    def with_quaternion(
        self,
        quaternion: tuple[float, float, float, float],
        *,
        timestamp: float | None = None,
    ) -> "Pose3D":
        return replace(
            self,
            qx=quaternion[0],
            qy=quaternion[1],
            qz=quaternion[2],
            qw=quaternion[3],
            timestamp=self.timestamp if timestamp is None else timestamp,
        )
