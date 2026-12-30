"""Capture the stationary pendant TCP as the canonical EZGripper frame."""

from __future__ import annotations

import argparse
from datetime import datetime, timezone
import math
from pathlib import Path
import time

import yaml

from .frame_math import average_transforms, quaternion_to_rpy


TF_DISCOVERY_TIMEOUT_S = 10.0


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Sample tool0 -> tool0_controller 50 times over five stationary seconds."
    )
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--parent-frame", default="tool0")
    parser.add_argument("--controller-frame", default="tool0_controller")
    parser.add_argument("--samples", type=int, default=50)
    parser.add_argument("--duration", type=float, default=5.0)
    parser.add_argument("--translation-spread-limit", type=float, default=0.0005)
    parser.add_argument("--orientation-spread-limit-deg", type=float, default=0.2)
    return parser


def main(args: list[str] | None = None) -> None:
    import rclpy
    from rclpy.duration import Duration
    from rclpy.node import Node
    from rclpy.time import Time
    from tf2_ros import Buffer, TransformException, TransformListener

    parsed, ros_args = build_parser().parse_known_args(args)
    if parsed.samples != 50 or not math.isclose(parsed.duration, 5.0, abs_tol=1e-9):
        raise SystemExit("safety capture requires exactly 50 samples over 5.0 seconds")
    if parsed.translation_spread_limit <= 0.0 or parsed.orientation_spread_limit_deg <= 0.0:
        raise SystemExit("spread limits must be positive")

    rclpy.init(args=ros_args)
    node = Node("capture_ezgripper_tcp_frame")
    buffer = Buffer(cache_time=Duration(seconds=6.0))
    listener = TransformListener(buffer, node)  # noqa: F841 - keeps subscription alive
    translations: list[tuple[float, float, float]] = []
    quaternions: list[tuple[float, float, float, float]] = []
    try:
        # A newly-created Python TF buffer is empty until this node spins and
        # dispatches subscription callbacks. A blocking lookup does not spin
        # the node, so doing the first lookup immediately creates a startup
        # race even when both frames are already being published.
        print(
            f"Waiting for {parsed.parent_frame} -> {parsed.controller_frame} TF...",
            flush=True,
        )
        discovery_deadline = time.monotonic() + TF_DISCOVERY_TIMEOUT_S
        last_discovery_error: TransformException | None = None
        while rclpy.ok() and time.monotonic() < discovery_deadline:
            rclpy.spin_once(node, timeout_sec=0.05)
            try:
                buffer.lookup_transform(
                    parsed.parent_frame,
                    parsed.controller_frame,
                    Time(),
                )
                break
            except TransformException as exc:
                last_discovery_error = exc
        else:
            detail = (
                str(last_discovery_error)
                if last_discovery_error is not None
                else "ROS shut down before the transform became available"
            )
            raise RuntimeError(
                f"could not resolve {parsed.parent_frame} -> "
                f"{parsed.controller_frame} within {TF_DISCOVERY_TIMEOUT_S:.1f} s: "
                f"{detail}"
            )

        start = time.monotonic()
        for index in range(parsed.samples):
            target_time = start + parsed.duration * index / (parsed.samples - 1)
            while rclpy.ok() and time.monotonic() < target_time:
                rclpy.spin_once(node, timeout_sec=min(0.05, target_time - time.monotonic()))
            try:
                transform = buffer.lookup_transform(
                    parsed.parent_frame,
                    parsed.controller_frame,
                    Time(),
                )
            except TransformException as exc:
                raise RuntimeError(
                    f"sample {index + 1}/50 could not resolve "
                    f"{parsed.parent_frame} -> {parsed.controller_frame}: {exc}"
                ) from exc
            translation = transform.transform.translation
            rotation = transform.transform.rotation
            translations.append((translation.x, translation.y, translation.z))
            quaternions.append((rotation.x, rotation.y, rotation.z, rotation.w))
        mean_t, mean_q, translation_spread, orientation_spread = average_transforms(
            translations, quaternions
        )
        if translation_spread >= parsed.translation_spread_limit:
            raise RuntimeError(
                f"translation spread {translation_spread * 1000.0:.3f} mm is not "
                f"below {parsed.translation_spread_limit * 1000.0:.3f} mm"
            )
        orientation_limit = math.radians(parsed.orientation_spread_limit_deg)
        if orientation_spread >= orientation_limit:
            raise RuntimeError(
                f"orientation spread {math.degrees(orientation_spread):.3f} deg is not "
                f"below {parsed.orientation_spread_limit_deg:.3f} deg"
            )
        roll, pitch, yaw = quaternion_to_rpy(mean_q)
        document = {
            "schema_version": 1,
            "calibration": {
                "state": "captured",
                "captured_at": datetime.now(timezone.utc).isoformat(),
                "source_parent_frame": parsed.parent_frame,
                "source_child_frame": parsed.controller_frame,
                "sample_count": parsed.samples,
                "sample_duration_s": parsed.duration,
                "translation_spread_m": translation_spread,
                "orientation_spread_deg": math.degrees(orientation_spread),
            },
            "transform": {
                "translation": dict(zip(("x", "y", "z"), mean_t, strict=True)),
                "rotation_xyzw": dict(zip(("x", "y", "z", "w"), mean_q, strict=True)),
                "rotation_rpy_rad": {
                    "roll": roll,
                    "pitch": pitch,
                    "yaw": yaw,
                },
            },
        }
        output = parsed.output.expanduser().resolve()
        output.parent.mkdir(parents=True, exist_ok=True)
        temporary = output.with_name(f".{output.name}.tmp")
        temporary.write_text(yaml.safe_dump(document, sort_keys=False), encoding="utf-8")
        temporary.replace(output)
        print(
            f"Captured {parsed.parent_frame} -> {parsed.controller_frame} to {output}; "
            f"spread={translation_spread * 1000.0:.3f} mm / "
            f"{math.degrees(orientation_spread):.3f} deg"
        )
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
