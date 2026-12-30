from __future__ import annotations

import math
import time
from collections.abc import Sequence
from typing import Any

from ....domain.joint import JointSample
from ....domain.pose import Pose3D


def message_timestamp(message: Any) -> float:
    header = getattr(message, "header", None)
    stamp = getattr(header, "stamp", None)
    if stamp is not None:
        value = float(stamp.sec) + float(stamp.nanosec) * 1e-9
        if value > 0.0 and math.isfinite(value):
            return value
    return time.time()


def joint_sample_from_message(
    message: Any, joint_names: tuple[str, ...]
) -> JointSample | None:
    by_name = {str(name): index for index, name in enumerate(message.name)}
    if any(name not in by_name for name in joint_names):
        return None
    indices = tuple(by_name[name] for name in joint_names)
    if not message.position or max(indices) >= len(message.position):
        return None
    positions = tuple(float(message.position[index]) for index in indices)
    velocities = (
        tuple(float(message.velocity[index]) for index in indices)
        if message.velocity and max(indices) < len(message.velocity)
        else None
    )
    efforts = (
        tuple(float(message.effort[index]) for index in indices)
        if message.effort and max(indices) < len(message.effort)
        else None
    )
    return JointSample(
        names=joint_names,
        positions=positions,
        velocities=velocities,
        efforts=efforts,
        timestamp=message_timestamp(message),
    )


def ordered_joint_positions(
    names: Sequence[str],
    positions: Sequence[float],
    expected_names: Sequence[str],
) -> tuple[float, ...] | None:
    """Return finite joint positions in the robot profile's canonical order."""

    if len(names) != len(positions):
        return None
    by_name = {str(name): index for index, name in enumerate(names)}
    if any(name not in by_name for name in expected_names):
        return None
    result = tuple(float(positions[by_name[name]]) for name in expected_names)
    if not all(math.isfinite(value) for value in result):
        return None
    return result


def pose_from_transform(transform: Any, frame_id: str, timestamp: float) -> Pose3D:
    value = transform.transform
    return Pose3D(
        x=float(value.translation.x),
        y=float(value.translation.y),
        z=float(value.translation.z),
        qx=float(value.rotation.x),
        qy=float(value.rotation.y),
        qz=float(value.rotation.z),
        qw=float(value.rotation.w),
        frame_id=frame_id,
        timestamp=timestamp,
    )


def pose_to_message(pose: Pose3D, node: Any, pose_message_type: Any) -> Any:
    message = pose_message_type()
    message.header.stamp = node.get_clock().now().to_msg()
    message.header.frame_id = pose.frame_id
    message.pose.position.x = pose.x
    message.pose.position.y = pose.y
    message.pose.position.z = pose.z
    message.pose.orientation.x = pose.qx
    message.pose.orientation.y = pose.qy
    message.pose.orientation.z = pose.qz
    message.pose.orientation.w = pose.qw
    return message
