"""Continuously compare the URDF EZGripper TCP with the pendant TCP."""

from __future__ import annotations

import math
from pathlib import Path
import time

import yaml

from .frame_math import quaternion_angular_distance, vector_norm
from .guard_logic import Observation, TcpGuardStateMachine, classify_measurement


def _calibration_is_authoritative(path: Path) -> bool:
    try:
        document = yaml.safe_load(path.read_text(encoding="utf-8"))
        return bool(
            isinstance(document, dict)
            and document.get("schema_version") == 1
            and isinstance(document.get("calibration"), dict)
            and document["calibration"].get("state") == "captured"
            and document["calibration"].get("sample_count") == 50
        )
    except (OSError, yaml.YAMLError):
        return False


def main(args: list[str] | None = None) -> None:
    import rclpy
    from ament_index_python.packages import get_package_share_directory
    from rclpy.duration import Duration
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from rclpy.time import Time
    from std_msgs.msg import Bool
    from std_srvs.srv import SetBool
    from tf2_ros import Buffer, TransformException, TransformListener

    class TcpFrameGuard(Node):
        def __init__(self) -> None:
            super().__init__("ezgripper_tcp_frame_guard")
            default_config = str(
                Path(get_package_share_directory("ezgripper_description"))
                / "config"
                / "ezgripper_tcp_v1.yaml"
            )
            self.declare_parameter("canonical_frame", "ezgripper_tcp")
            self.declare_parameter("controller_frame", "tool0_controller")
            self.declare_parameter("status_topic", "/ezgripper/tcp_frame_valid")
            self.declare_parameter("frame_config_file", default_config)
            self.declare_parameter("translation_tolerance_m", 0.002)
            self.declare_parameter("orientation_tolerance_deg", 1.0)
            self.declare_parameter("maximum_tf_age_s", 0.5)
            self.declare_parameter("qualification_s", 1.0)
            self.declare_parameter("mismatch_limit", 5)
            self.declare_parameter("sample_period_s", 0.1)
            self.declare_parameter("servo_pause_service", "/servo_node/pause_servo")

            self._canonical_frame = str(self.get_parameter("canonical_frame").value)
            self._controller_frame = str(self.get_parameter("controller_frame").value)
            self._config_path = Path(
                str(self.get_parameter("frame_config_file").value)
            ).expanduser()
            self._translation_tolerance = float(
                self.get_parameter("translation_tolerance_m").value
            )
            self._orientation_tolerance = math.radians(
                float(self.get_parameter("orientation_tolerance_deg").value)
            )
            self._maximum_age = float(self.get_parameter("maximum_tf_age_s").value)
            for name, value in (
                ("translation_tolerance_m", self._translation_tolerance),
                ("orientation_tolerance_deg", self._orientation_tolerance),
                ("maximum_tf_age_s", self._maximum_age),
            ):
                if not math.isfinite(value) or value <= 0.0:
                    raise ValueError(f"{name} must be finite and positive")
            self._authoritative = _calibration_is_authoritative(self._config_path)
            self._state = TcpGuardStateMachine(
                qualification_s=float(self.get_parameter("qualification_s").value),
                mismatch_limit=int(self.get_parameter("mismatch_limit").value),
            )
            status_qos = QoSProfile(
                depth=1,
                reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.TRANSIENT_LOCAL,
            )
            self._publisher = self.create_publisher(
                Bool, str(self.get_parameter("status_topic").value), status_qos
            )
            self._pause_client = self.create_client(
                SetBool, str(self.get_parameter("servo_pause_service").value)
            )
            self._tf_buffer = Buffer(cache_time=Duration(seconds=2.0))
            self._tf_listener = TransformListener(self._tf_buffer, self)
            self._last_observation: Observation | None = None
            self.create_timer(float(self.get_parameter("sample_period_s").value), self._tick)
            if not self._authoritative:
                self.get_logger().error(
                    f"TCP frame calibration is not authoritative: {self._config_path}; "
                    "run capture_tcp_frame and rebuild before enabling motion"
                )

        def _observe(self) -> tuple[Observation, float, float, float]:
            if not self._authoritative:
                return (
                    classify_measurement(
                        authoritative=False,
                        transform_available=False,
                    ),
                    math.inf,
                    math.inf,
                    math.inf,
                )
            try:
                transform = self._tf_buffer.lookup_transform(
                    self._canonical_frame, self._controller_frame, Time()
                )
            except TransformException:
                return (
                    classify_measurement(
                        authoritative=True,
                        transform_available=False,
                    ),
                    math.inf,
                    math.inf,
                    math.inf,
                )
            stamp = transform.header.stamp
            stamp_seconds = float(stamp.sec) + float(stamp.nanosec) / 1_000_000_000.0
            age = self.get_clock().now().nanoseconds / 1_000_000_000.0 - stamp_seconds
            translation = transform.transform.translation
            translation_error = vector_norm((translation.x, translation.y, translation.z))
            rotation = transform.transform.rotation
            orientation_error = quaternion_angular_distance(
                (rotation.x, rotation.y, rotation.z, rotation.w),
                (0.0, 0.0, 0.0, 1.0),
            )
            observation = classify_measurement(
                authoritative=True,
                transform_available=True,
                timestamp_valid=stamp_seconds > 0.0,
                age_s=age,
                translation_error_m=translation_error,
                orientation_error_rad=orientation_error,
                maximum_age_s=self._maximum_age,
                translation_tolerance_m=self._translation_tolerance,
                orientation_tolerance_rad=self._orientation_tolerance,
            )
            return observation, translation_error, orientation_error, age

        def _tick(self) -> None:
            observation, translation_error, orientation_error, age = self._observe()
            decision = self._state.update(observation, time.monotonic())
            message = Bool()
            message.data = decision.valid
            self._publisher.publish(message)
            if observation != self._last_observation or decision.changed:
                status_message = (
                    f"TCP frame guard {observation.value}: valid={decision.valid}, "
                    f"translation={translation_error * 1000.0:.3f} mm, "
                    f"rotation={math.degrees(orientation_error):.3f} deg, "
                    f"age={age:.3f} s, mismatch_count={decision.consecutive_mismatches}"
                )
                # rclpy keys logger call sites by source location and rejects a
                # severity change at the same call site. Keep INFO and WARNING
                # on distinct lines so a normal invalid -> valid transition
                # cannot crash the safety node.
                if decision.valid:
                    self.get_logger().info(status_message)
                else:
                    self.get_logger().warning(status_message)
            if decision.changed and not decision.valid:
                self._pause_servo()
            self._last_observation = observation

        def _pause_servo(self) -> None:
            if not self._pause_client.service_is_ready():
                self.get_logger().error("TCP became invalid; Servo pause service is unavailable")
                return
            request = SetBool.Request()
            request.data = True
            self._pause_client.call_async(request)

    rclpy.init(args=args)
    node = TcpFrameGuard()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
