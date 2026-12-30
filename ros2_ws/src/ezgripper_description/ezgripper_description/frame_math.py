"""Dependency-free rigid-transform math used by capture and guard nodes."""

from __future__ import annotations

import math
from collections.abc import Sequence


Vector3 = tuple[float, float, float]
Quaternion = tuple[float, float, float, float]


def vector_norm(vector: Sequence[float]) -> float:
    return math.sqrt(sum(float(value) ** 2 for value in vector))


def normalize_quaternion(quaternion: Sequence[float]) -> Quaternion:
    values = tuple(float(value) for value in quaternion)
    if len(values) != 4 or not all(math.isfinite(value) for value in values):
        raise ValueError("quaternion must contain four finite values")
    norm = vector_norm(values)
    if norm <= 1e-12:
        raise ValueError("quaternion norm is zero")
    return tuple(value / norm for value in values)  # type: ignore[return-value]


def quaternion_angular_distance(left: Sequence[float], right: Sequence[float]) -> float:
    a = normalize_quaternion(left)
    b = normalize_quaternion(right)
    dot = abs(sum(x * y for x, y in zip(a, b, strict=True)))
    return 2.0 * math.acos(max(-1.0, min(1.0, dot)))


def average_quaternions(quaternions: Sequence[Sequence[float]]) -> Quaternion:
    if not quaternions:
        raise ValueError("at least one quaternion is required")
    normalized = [normalize_quaternion(value) for value in quaternions]
    reference = normalized[0]
    aligned = [
        tuple(-value for value in quaternion)
        if sum(a * b for a, b in zip(reference, quaternion, strict=True)) < 0.0
        else quaternion
        for quaternion in normalized
    ]
    return normalize_quaternion(
        tuple(sum(value[index] for value in aligned) for index in range(4))
    )


def quaternion_to_rpy(quaternion: Sequence[float]) -> Vector3:
    x, y, z, w = normalize_quaternion(quaternion)
    sin_roll = 2.0 * (w * x + y * z)
    cos_roll = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(sin_roll, cos_roll)
    sin_pitch = 2.0 * (w * y - z * x)
    pitch = math.copysign(math.pi / 2.0, sin_pitch) if abs(sin_pitch) >= 1.0 else math.asin(sin_pitch)
    sin_yaw = 2.0 * (w * z + x * y)
    cos_yaw = 1.0 - 2.0 * (y * y + z * z)
    return roll, pitch, math.atan2(sin_yaw, cos_yaw)


def average_transforms(
    translations: Sequence[Sequence[float]],
    quaternions: Sequence[Sequence[float]],
) -> tuple[Vector3, Quaternion, float, float]:
    if not translations or len(translations) != len(quaternions):
        raise ValueError("translation and quaternion samples must be non-empty and paired")
    clean_translations = [tuple(float(value) for value in sample) for sample in translations]
    if any(
        len(sample) != 3 or not all(math.isfinite(value) for value in sample)
        for sample in clean_translations
    ):
        raise ValueError("translations must contain three finite values")
    mean_translation = tuple(
        sum(sample[index] for sample in clean_translations) / len(clean_translations)
        for index in range(3)
    )
    mean_quaternion = average_quaternions(quaternions)
    translation_spread = max(
        vector_norm(tuple(a - b for a, b in zip(left, right, strict=True)))
        for left in clean_translations
        for right in clean_translations
    )
    orientation_spread = max(
        quaternion_angular_distance(left, right)
        for left in quaternions
        for right in quaternions
    )
    return (
        mean_translation,  # type: ignore[arg-type]
        mean_quaternion,
        translation_spread,
        orientation_spread,
    )
