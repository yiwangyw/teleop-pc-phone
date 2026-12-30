"""Receive fixed-phone JPEG frames and publish camera-to-AprilTag TF."""

from __future__ import annotations

import hmac
import json
import math
import ssl
import threading
import time
from collections import deque
from contextlib import suppress
from datetime import datetime, timezone
from typing import Any

from ezgripper_description.paths import project_path

import cv2
from geometry_msgs.msg import TransformStamped
import numpy as np
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_ros import TransformBroadcaster

from teleop_fps_external_calibration.apriltag_tf_tracker import (
    create_detector_parameters,
    load_apriltag_dictionary,
    load_intrinsics,
    solve_tag_pose,
)
from teleop_fps_external_calibration.geometry import (
    rotation_matrix_to_quaternion_xyzw,
)

from .protocol import PROTOCOL_VERSION, ProtocolError, encode_message, parse_object
from .settings import read_secret


class PhoneAprilTagTracker(Node):
    def __init__(self) -> None:
        super().__init__("phone_apriltag_tracker")
        self.declare_parameter("bind_host", "0.0.0.0")
        self.declare_parameter("port", 8766)
        self.declare_parameter("certificate_file", "")
        self.declare_parameter("private_key_file", "")
        self.declare_parameter("auth_token_file", "")
        self.declare_parameter("physical_camera_id", "0")
        self.declare_parameter("frame_width", 1920)
        self.declare_parameter("frame_height", 1080)
        self.declare_parameter("processing_hz", 15.0)
        self.declare_parameter("max_jpeg_bytes", 4 * 1024 * 1024)
        self.declare_parameter("capture_only", False)
        self.declare_parameter(
            "intrinsic_capture_directory",
            "project://calibration/android_phone/intrinsic_photos",
        )
        self.declare_parameter("intrinsics_file", "")
        self.declare_parameter("camera_frame", "android_phone_camera_optical_frame")
        self.declare_parameter("tag_frame", "tag_0")
        self.declare_parameter("tag_family", "tag36h11")
        self.declare_parameter("tag_id", 0)
        self.declare_parameter("tag_size_m", 0.080)
        self.declare_parameter("max_reprojection_error_px", 2.0)
        self.declare_parameter("max_detection_age_s", 0.5)

        self.bind_host = self._string("bind_host")
        self.port = self._integer("port")
        self.certificate_file = project_path(self._string("certificate_file"))
        self.private_key_file = project_path(self._string("private_key_file"))
        self.auth_token = read_secret(project_path(self._string("auth_token_file")))
        self.physical_camera_id = self._string("physical_camera_id")
        self.frame_width = self._integer("frame_width")
        self.frame_height = self._integer("frame_height")
        self.processing_hz = self._double("processing_hz")
        self.max_jpeg_bytes = self._integer("max_jpeg_bytes")
        self.capture_only = bool(self.get_parameter("capture_only").value)
        self.intrinsic_capture_directory = project_path(self._string("intrinsic_capture_directory"))
        self.camera_frame = self._string("camera_frame")
        self.tag_frame = self._string("tag_frame")
        self.tag_id = self._integer("tag_id")
        self.tag_size_m = self._double("tag_size_m")
        self.max_error_px = self._double("max_reprojection_error_px")
        self.max_age_s = self._double("max_detection_age_s")
        if self._string("tag_family") != "tag36h11":
            raise ValueError("only tag36h11 is supported")
        if self.tag_id < 0:
            raise ValueError("tag_id must be non-negative")
        for name, value in (
            ("processing_hz", self.processing_hz),
            ("tag_size_m", self.tag_size_m),
            ("max_reprojection_error_px", self.max_error_px),
            ("max_detection_age_s", self.max_age_s),
        ):
            if not math.isfinite(value) or value <= 0.0:
                raise ValueError(f"{name} must be finite and positive")

        self.camera_matrix: np.ndarray | None = None
        self.distortion: np.ndarray | None = None
        self.dictionary: Any | None = None
        self.detector_parameters: Any | None = None
        self._capture_frame_size: tuple[int, int] | None = None
        if not self.capture_only:
            intrinsics_path = project_path(self._string("intrinsics_file"))
            self.camera_matrix, self.distortion, size = load_intrinsics(intrinsics_path)
            configured_size = (self.frame_width, self.frame_height)
            if size != configured_size:
                self.get_logger().warning(
                    f"Configured phone frame size {configured_size[0]}x"
                    f"{configured_size[1]} is stale; using calibrated intrinsics "
                    f"size {size[0]}x{size[1]}"
                )
            self.frame_width, self.frame_height = size
            self.dictionary = load_apriltag_dictionary()
            self.detector_parameters = create_detector_parameters()
        self._frames: deque[np.ndarray] = deque(maxlen=1)
        self._latest_frame: np.ndarray | None = None
        self._frame_lock = threading.Lock()
        self._status_lock = threading.RLock()
        self._client_lock = threading.Lock()
        self._server: Any | None = None
        self._server_thread: threading.Thread | None = None
        self.last_valid_monotonic: float | None = None
        self.last_error_px: float | None = None
        self.last_status = "waiting for authenticated phone frames"
        self.received_frames = 0
        self.receive_rate_hz = 0.0
        self.last_frame_monotonic: float | None = None

        self.tf_broadcaster = TransformBroadcaster(self)
        self.status_publisher = self.create_publisher(
            String, "/external_calibration/tracker_status", 10
        )
        self.health_service = self.create_service(
            Trigger, "/external_calibration/tracker_ready", self._health_callback
        )
        self.capture_service = self.create_service(
            Trigger,
            "/android_phone_calibration/save_intrinsic_frame",
            self._save_intrinsic_frame,
        )
        self.timer = self.create_timer(1.0 / self.processing_hz, self._process_latest)
        self._start_server()
        self.get_logger().info(
            f"Phone calibration frames: wss://{self.bind_host}:{self.port}; "
            f"TF {self.camera_frame} -> {self.tag_frame}"
        )

    def _start_server(self) -> None:
        try:
            from websockets.sync.server import serve
        except ModuleNotFoundError as exc:
            raise RuntimeError("websockets 15 is required") from exc
        context = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
        context.minimum_version = ssl.TLSVersion.TLSv1_2
        context.load_cert_chain(str(self.certificate_file), str(self.private_key_file))
        self._server = serve(
            self._handle_phone,
            self.bind_host,
            self.port,
            ssl=context,
            max_size=self.max_jpeg_bytes,
            compression=None,
            ping_interval=10.0,
            ping_timeout=5.0,
        )
        self._server_thread = threading.Thread(
            target=self._server.serve_forever,
            name="phone-calibration-websocket",
            daemon=False,
        )
        self._server_thread.start()

    def _handle_phone(self, websocket: Any) -> None:
        if not self._client_lock.acquire(blocking=False):
            websocket.close(code=1013, reason="another calibration phone is connected")
            return
        try:
            hello = parse_object(websocket.recv(timeout=5.0))
            frame_size = self._validate_hello(hello)
            with self._status_lock:
                self.received_frames = 0
                self.receive_rate_hz = 0.0
                self.last_frame_monotonic = None
            websocket.send(
                encode_message(
                    "calibration_hello_ack",
                    physical_camera_id=self.physical_camera_id,
                    width=frame_size[0],
                    height=frame_size[1],
                )
            )
            for raw in websocket:
                if not isinstance(raw, bytes):
                    raise ProtocolError("binary_required", "calibration frames must be JPEG bytes")
                array = np.frombuffer(raw, dtype=np.uint8)
                frame = cv2.imdecode(array, cv2.IMREAD_COLOR)
                if frame is None:
                    raise ProtocolError("invalid_jpeg", "OpenCV could not decode the frame")
                if (frame.shape[1], frame.shape[0]) != frame_size:
                    raise ProtocolError(
                        "camera_mismatch",
                        "JPEG size differs from the negotiated camera resolution",
                    )
                received_at = time.monotonic()
                with self._status_lock:
                    previous_received_at = self.last_frame_monotonic
                    self.received_frames += 1
                    frame_id = self.received_frames
                    if previous_received_at is not None:
                        interval = received_at - previous_received_at
                        if interval > 0.0:
                            instantaneous_hz = 1.0 / interval
                            self.receive_rate_hz = (
                                instantaneous_hz
                                if self.receive_rate_hz == 0.0
                                else 0.8 * self.receive_rate_hz + 0.2 * instantaneous_hz
                            )
                    self.last_frame_monotonic = received_at
                with self._frame_lock:
                    self._frames.append(frame)
                    self._latest_frame = frame
                ready, age, status, error = self._health_values()
                websocket.send(
                    encode_message(
                        "calibration_state",
                        frame_id=frame_id,
                        frame_bytes=len(raw),
                        transport_hz=round(self.receive_rate_hz, 1),
                        ready=ready,
                        status=status,
                        detection_age_s=age,
                        reprojection_error_px=error,
                    )
                )
        except (ProtocolError, TimeoutError) as exc:
            with suppress(Exception):
                websocket.send(
                    encode_message(
                        "error",
                        code=getattr(exc, "code", "hello_timeout"),
                        message=str(exc),
                    )
                )
            with suppress(Exception):
                websocket.close(code=1008, reason=getattr(exc, "code", "protocol_error"))
        except Exception as exc:
            self.get_logger().warning(f"phone calibration connection ended: {exc}")
        finally:
            self._client_lock.release()

    def _validate_hello(self, hello: dict[str, Any]) -> tuple[int, int]:
        if hello.get("v") != PROTOCOL_VERSION or hello.get("type") != "calibration_hello":
            raise ProtocolError("version_mismatch", "a protocol v2 calibration_hello is required")
        token = hello.get("token")
        if not isinstance(token, str) or not hmac.compare_digest(
            token.encode("utf-8"), self.auth_token.encode("utf-8")
        ):
            raise ProtocolError("authentication_failed", "invalid calibration token")
        if hello.get("physical_camera_id") != self.physical_camera_id:
            raise ProtocolError("camera_mismatch", "physical camera ID is not calibrated")
        width = hello.get("width")
        height = hello.get("height")
        if (
            isinstance(width, bool)
            or not isinstance(width, int)
            or isinstance(height, bool)
            or not isinstance(height, int)
            or not 1 <= width <= 16384
            or not 1 <= height <= 16384
        ):
            raise ProtocolError("invalid_input", "camera resolution is invalid")
        frame_size = (width, height)
        if self.capture_only:
            if self._capture_frame_size is None:
                self._capture_frame_size = frame_size
                self.frame_width, self.frame_height = frame_size
                self.get_logger().info(
                    f"Intrinsic capture locked to phone resolution {width}x{height}"
                )
            elif frame_size != self._capture_frame_size:
                raise ProtocolError(
                    "camera_mismatch",
                    "camera resolution changed during intrinsic capture",
                )
            return frame_size
        if frame_size != (self.frame_width, self.frame_height):
            raise ProtocolError("camera_mismatch", "camera resolution is not calibrated")
        return frame_size

    def _detect_tag(self, frame: np.ndarray) -> np.ndarray:
        if self.dictionary is None or self.detector_parameters is None:
            raise RuntimeError("AprilTag tracking is disabled in intrinsic capture mode")
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        corners, ids, _rejected = cv2.aruco.detectMarkers(
            gray, self.dictionary, parameters=self.detector_parameters
        )
        detected = [] if ids is None else ids.reshape(-1).astype(int).tolist()
        matches = [index for index, value in enumerate(detected) if value == self.tag_id]
        if len(matches) != 1:
            raise RuntimeError(
                f"tag {self.tag_id} not uniquely detected (visible IDs: {detected})"
            )
        return np.asarray(corners[matches[0]], dtype=np.float64).reshape(4, 2)

    def _process_latest(self) -> None:
        with self._frame_lock:
            frame = self._frames.pop() if self._frames else None
            self._frames.clear()
        if frame is None:
            self._publish_status()
            return
        if self.capture_only:
            with self._status_lock:
                self.last_status = "frame ready for explicit intrinsic capture"
            self._publish_status()
            return
        try:
            points = self._detect_tag(frame)
            if self.camera_matrix is None or self.distortion is None:
                raise RuntimeError("phone intrinsics are unavailable")
            _rotation_vector, translation, rotation_matrix, error_px = solve_tag_pose(
                points, self.camera_matrix, self.distortion, self.tag_size_m
            )
            if error_px > self.max_error_px:
                raise RuntimeError(
                    f"reprojection RMSE {error_px:.3f} px exceeds {self.max_error_px:.3f} px"
                )
            quaternion = rotation_matrix_to_quaternion_xyzw(rotation_matrix)
            transform = TransformStamped()
            transform.header.stamp = self.get_clock().now().to_msg()
            transform.header.frame_id = self.camera_frame
            transform.child_frame_id = self.tag_frame
            transform.transform.translation.x = float(translation[0])
            transform.transform.translation.y = float(translation[1])
            transform.transform.translation.z = float(translation[2])
            transform.transform.rotation.x = float(quaternion[0])
            transform.transform.rotation.y = float(quaternion[1])
            transform.transform.rotation.z = float(quaternion[2])
            transform.transform.rotation.w = float(quaternion[3])
            self.tf_broadcaster.sendTransform(transform)
            with self._status_lock:
                self.last_valid_monotonic = time.monotonic()
                self.last_error_px = error_px
                self.last_status = "tracking"
        except RuntimeError as exc:
            with self._status_lock:
                self.last_error_px = None
                self.last_status = str(exc)
        self._publish_status()

    def _health_values(self) -> tuple[bool, float | None, str, float | None]:
        with self._status_lock:
            age = (
                None
                if self.last_valid_monotonic is None
                else time.monotonic() - self.last_valid_monotonic
            )
            ready = self.last_status == "tracking" and age is not None and age <= self.max_age_s
            return ready, age, self.last_status, self.last_error_px

    def _publish_status(self) -> None:
        ready, age, status, error = self._health_values()
        with self._status_lock:
            frame_age = (
                None
                if self.last_frame_monotonic is None
                else time.monotonic() - self.last_frame_monotonic
            )
            received_frames = self.received_frames
            receive_rate_hz = self.receive_rate_hz
        message = String()
        message.data = json.dumps(
            {
                "ready": ready,
                "status": status,
                "detection_age_s": age,
                "reprojection_error_px": error,
                "received_frames": received_frames,
                "transport_hz": round(receive_rate_hz, 1),
                "last_frame_age_s": frame_age,
                "tag_id": self.tag_id,
                "tag_size_m": self.tag_size_m,
            },
            separators=(",", ":"),
        )
        self.status_publisher.publish(message)

    def _health_callback(self, _request: Any, response: Any) -> Any:
        ready, age, status, error = self._health_values()
        response.success = ready
        response.message = json.dumps(
            {
                "ready": ready,
                "status": status,
                "detection_age_s": age,
                "reprojection_error_px": error,
            },
            separators=(",", ":"),
        )
        return response

    def _save_intrinsic_frame(self, _request: Any, response: Any) -> Any:
        with self._frame_lock:
            frame = None if self._latest_frame is None else self._latest_frame.copy()
        if frame is None:
            response.success = False
            response.message = "no authenticated phone frame has been received"
            return response
        self.intrinsic_capture_directory.mkdir(parents=True, exist_ok=True)
        timestamp = datetime.now(timezone.utc).strftime("%Y%m%d_%H%M%S_%f")
        path = self.intrinsic_capture_directory / f"android_phone_{timestamp}.jpg"
        response.success = bool(cv2.imwrite(str(path), frame))
        response.message = str(path) if response.success else "OpenCV could not save the frame"
        return response

    def _string(self, name: str) -> str:
        value = str(self.get_parameter(name).value).strip()
        if not value:
            raise ValueError(f"{name} must not be empty")
        return value

    def _integer(self, name: str) -> int:
        return int(self.get_parameter(name).value)

    def _double(self, name: str) -> float:
        return float(self.get_parameter(name).value)

    def destroy_node(self) -> bool:
        if self._server is not None:
            self._server.shutdown()
        if self._server_thread is not None:
            self._server_thread.join(timeout=3.0)
        return super().destroy_node()


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node: PhoneAprilTagTracker | None = None
    try:
        node = PhoneAprilTagTracker()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
