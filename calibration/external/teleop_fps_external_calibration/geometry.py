"""Pure geometry helpers shared by the tracker and motion sampler."""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Sequence

import numpy as np


@dataclass(frozen=True)
class OrientationTarget:
    """One orientation in the calibration sequence."""

    label: str
    quaternion_xyzw: tuple[float, float, float, float]


def normalize_quaternion_xyzw(values: Sequence[float]) -> np.ndarray:
    quaternion = np.asarray(values, dtype=np.float64).reshape(4)
    norm = float(np.linalg.norm(quaternion))
    if not np.all(np.isfinite(quaternion)) or norm < 1e-12:
        raise ValueError("quaternion must be finite and non-zero")
    return quaternion / norm


def multiply_quaternions_xyzw(
    left_values: Sequence[float], right_values: Sequence[float]
) -> np.ndarray:
    """Compose two XYZW quaternions as ``left * right``."""
    left = normalize_quaternion_xyzw(left_values)
    right = normalize_quaternion_xyzw(right_values)
    lx, ly, lz, lw = left
    rx, ry, rz, rw = right
    return normalize_quaternion_xyzw(
        (
            lw * rx + lx * rw + ly * rz - lz * ry,
            lw * ry - lx * rz + ly * rw + lz * rx,
            lw * rz + lx * ry - ly * rx + lz * rw,
            lw * rw - lx * rx - ly * ry - lz * rz,
        )
    )


def axis_angle_quaternion_xyzw(axis: int, angle_radians: float) -> np.ndarray:
    if axis not in (0, 1, 2):
        raise ValueError("axis must be 0, 1, or 2")
    if not math.isfinite(angle_radians):
        raise ValueError("angle must be finite")
    result = np.zeros(4, dtype=np.float64)
    result[axis] = math.sin(angle_radians / 2.0)
    result[3] = math.cos(angle_radians / 2.0)
    return result


def calibration_orientation_targets(
    reference_xyzw: Sequence[float], offsets_degrees: Sequence[float]
) -> tuple[OrientationTarget, ...]:
    """Create reference plus positive/negative local rotations about XYZ."""
    reference = normalize_quaternion_xyzw(reference_xyzw)
    offsets = tuple(float(value) for value in offsets_degrees)
    if not offsets or any(not math.isfinite(value) or value <= 0.0 for value in offsets):
        raise ValueError("orientation offsets must be finite positive values")

    targets = [OrientationTarget("reference", tuple(reference))]
    axis_names = ("roll", "pitch", "yaw")
    for axis, axis_name in enumerate(axis_names):
        for magnitude in offsets:
            for sign in (1.0, -1.0):
                signed_degrees = sign * magnitude
                delta = axis_angle_quaternion_xyzw(
                    axis, math.radians(signed_degrees)
                )
                target = multiply_quaternions_xyzw(reference, delta)
                targets.append(
                    OrientationTarget(
                        f"{axis_name} {signed_degrees:+g} deg",
                        tuple(float(value) for value in target),
                    )
                )
    return tuple(targets)


def tag_object_points(tag_size_m: float) -> np.ndarray:
    """Return AprilTag corners in OpenCV IPPE_SQUARE order."""
    if not math.isfinite(tag_size_m) or tag_size_m <= 0.0:
        raise ValueError("tag size must be finite and positive")
    half_size = tag_size_m / 2.0
    return np.array(
        [
            [-half_size, half_size, 0.0],
            [half_size, half_size, 0.0],
            [half_size, -half_size, 0.0],
            [-half_size, -half_size, 0.0],
        ],
        dtype=np.float64,
    )


def rotation_matrix_to_quaternion_xyzw(matrix_values: Sequence[Sequence[float]]) -> np.ndarray:
    """Convert a proper 3x3 rotation matrix to a normalized XYZW quaternion."""
    matrix = np.asarray(matrix_values, dtype=np.float64)
    if matrix.shape != (3, 3) or not np.all(np.isfinite(matrix)):
        raise ValueError("rotation matrix must be a finite 3x3 matrix")

    trace = float(np.trace(matrix))
    if trace > 0.0:
        scale = math.sqrt(trace + 1.0) * 2.0
        w = 0.25 * scale
        x = (matrix[2, 1] - matrix[1, 2]) / scale
        y = (matrix[0, 2] - matrix[2, 0]) / scale
        z = (matrix[1, 0] - matrix[0, 1]) / scale
    else:
        diagonal_index = int(np.argmax(np.diag(matrix)))
        if diagonal_index == 0:
            scale = math.sqrt(1.0 + matrix[0, 0] - matrix[1, 1] - matrix[2, 2]) * 2.0
            x = 0.25 * scale
            y = (matrix[0, 1] + matrix[1, 0]) / scale
            z = (matrix[0, 2] + matrix[2, 0]) / scale
            w = (matrix[2, 1] - matrix[1, 2]) / scale
        elif diagonal_index == 1:
            scale = math.sqrt(1.0 + matrix[1, 1] - matrix[0, 0] - matrix[2, 2]) * 2.0
            x = (matrix[0, 1] + matrix[1, 0]) / scale
            y = 0.25 * scale
            z = (matrix[1, 2] + matrix[2, 1]) / scale
            w = (matrix[0, 2] - matrix[2, 0]) / scale
        else:
            scale = math.sqrt(1.0 + matrix[2, 2] - matrix[0, 0] - matrix[1, 1]) * 2.0
            x = (matrix[0, 2] + matrix[2, 0]) / scale
            y = (matrix[1, 2] + matrix[2, 1]) / scale
            z = 0.25 * scale
            w = (matrix[1, 0] - matrix[0, 1]) / scale
    return normalize_quaternion_xyzw((x, y, z, w))
