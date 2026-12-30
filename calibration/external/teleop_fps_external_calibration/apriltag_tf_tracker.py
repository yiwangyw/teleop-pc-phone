"""Track one AprilTag from a V4L2 camera and publish camera-to-tag TF."""

from __future__ import annotations

import json
import math
import time
from pathlib import Path

import cv2
from geometry_msgs.msg import TransformStamped
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_ros import TransformBroadcaster

from .geometry import rotation_matrix_to_quaternion_xyzw, tag_object_points


WINDOW_NAME = "External calibration: AprilTag tracker"


def load_apriltag_dictionary():
    """Load tag36h11 without triggering Ubuntu Noble's OpenCV binding crash."""
    legacy_loader = getattr(cv2.aruco, "Dictionary_get", None)
    if legacy_loader is not None:
        return legacy_loader(cv2.aruco.DICT_APRILTAG_36h11)
    return cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)


def create_detector_parameters():
    """Create mutable detector settings with old and new OpenCV bindings."""
    legacy_factory = getattr(cv2.aruco, "DetectorParameters_create", None)
    if legacy_factory is not None:
        parameters = legacy_factory()
    else:
        parameters = cv2.aruco.DetectorParameters()
    parameters.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    parameters.cornerRefinementWinSize = 5
    parameters.cornerRefinementMaxIterations = 50
    parameters.cornerRefinementMinAccuracy = 0.001
    return parameters


def load_intrinsics(path: Path) -> tuple[np.ndarray, np.ndarray, tuple[int, int]]:
    if not path.is_file():
        raise FileNotFoundError(f"intrinsic calibration does not exist: {path}")
    storage = cv2.FileStorage(str(path), cv2.FILE_STORAGE_READ)
    if not storage.isOpened():
        raise RuntimeError(f"OpenCV could not open intrinsic calibration: {path}")
    try:
        camera_matrix = storage.getNode("camera_matrix").mat()
        distortion = storage.getNode("distortion_coefficients").mat()
        width = int(storage.getNode("image_width").real())
        height = int(storage.getNode("image_height").real())
    finally:
        storage.release()

    if camera_matrix is None or camera_matrix.shape != (3, 3):
        raise RuntimeError("intrinsic file has no valid 3x3 camera_matrix")
    if distortion is None or distortion.size not in {4, 5, 8, 12, 14}:
        raise RuntimeError("intrinsic file has invalid distortion_coefficients")
    if width <= 0 or height <= 0:
        raise RuntimeError("intrinsic file has an invalid image size")
    return (
        np.asarray(camera_matrix, dtype=np.float64),
        np.asarray(distortion, dtype=np.float64),
        (width, height),
    )


def solve_tag_pose(
    image_points: np.ndarray,
    camera_matrix: np.ndarray,
    distortion: np.ndarray,
    tag_size_m: float,
) -> tuple[np.ndarray, np.ndarray, np.ndarray, float]:
    object_points = tag_object_points(tag_size_m)
    solved, rotation_vector, translation_vector = cv2.solvePnP(
        object_points,
        np.ascontiguousarray(image_points, dtype=np.float64),
        camera_matrix,
        distortion,
        flags=cv2.SOLVEPNP_IPPE_SQUARE,
    )
    if not solved:
        raise RuntimeError("solvePnP failed")
    translation = translation_vector.reshape(3)
    if not np.all(np.isfinite(translation)) or translation[2] <= 0.0:
        raise RuntimeError("solvePnP returned an invalid or behind-camera pose")

    rotation_matrix, _ = cv2.Rodrigues(rotation_vector)
    projected, _ = cv2.projectPoints(
        object_points,
        rotation_vector,
        translation_vector,
        camera_matrix,
        distortion,
    )
    residual = projected.reshape(4, 2) - image_points
    error_px = float(np.sqrt(np.mean(np.sum(residual**2, axis=1))))
    if not math.isfinite(error_px):
        raise RuntimeError("solvePnP returned a non-finite reprojection error")
    return rotation_vector, translation, rotation_matrix, error_px


class AprilTagTfTracker(Node):
    def __init__(self) -> None:
        super().__init__("apriltag_tf_tracker")
        self.declare_parameter("camera_device", "/dev/v4l/by-id/REPLACE_TOP")
        self.declare_parameter("frame_width", 1920)
        self.declare_parameter("frame_height", 1080)
        self.declare_parameter("fps", 30.0)
        self.declare_parameter("intrinsics_file", "")
        self.declare_parameter("camera_frame", "camera_video2_optical_frame")
        self.declare_parameter("tag_frame", "tag_0")
        self.declare_parameter("tag_family", "tag36h11")
        self.declare_parameter("tag_id", 0)
        self.declare_parameter("tag_size_m", 0.080)
        self.declare_parameter("axis_length_m", 0.050)
        self.declare_parameter("max_reprojection_error_px", 2.0)
        self.declare_parameter("max_detection_age_s", 0.5)
        self.declare_parameter("show_preview", True)

        self.camera_device = self._string_parameter("camera_device")
        self.frame_width = self._integer_parameter("frame_width")
        self.frame_height = self._integer_parameter("frame_height")
        self.fps = self._double_parameter("fps")
        configured_intrinsics = self._string_parameter("intrinsics_file")
        if not configured_intrinsics:
            raise ValueError("Set intrinsics_file to a measured camera calibration")
        self.intrinsics_path = Path(configured_intrinsics)
        self.camera_frame = self._string_parameter("camera_frame")
        self.tag_frame = self._string_parameter("tag_frame")
        self.tag_id = self._integer_parameter("tag_id")
        self.tag_size_m = self._double_parameter("tag_size_m")
        self.axis_length_m = self._double_parameter("axis_length_m")
        self.max_error_px = self._double_parameter("max_reprojection_error_px")
        self.max_age_s = self._double_parameter("max_detection_age_s")
        self.show_preview = self.get_parameter("show_preview").value

        if self._string_parameter("tag_family") != "tag36h11":
            raise ValueError("only the tag36h11 family is supported")
        if self.tag_id < 0:
            raise ValueError("tag_id must be non-negative")
        for name, value in (
            ("fps", self.fps),
            ("tag_size_m", self.tag_size_m),
            ("axis_length_m", self.axis_length_m),
            ("max_reprojection_error_px", self.max_error_px),
            ("max_detection_age_s", self.max_age_s),
        ):
            if not math.isfinite(value) or value <= 0.0:
                raise ValueError(f"{name} must be finite and positive")

        self.camera_matrix, self.distortion, calibrated_size = load_intrinsics(
            self.intrinsics_path
        )
        requested_size = (self.frame_width, self.frame_height)
        if calibrated_size != requested_size:
            raise RuntimeError(
                f"requested camera size {requested_size} does not match calibrated "
                f"size {calibrated_size}"
            )

        self.dictionary = load_apriltag_dictionary()
        self.detector_parameters = create_detector_parameters()

        self.capture = cv2.VideoCapture(self.camera_device, cv2.CAP_V4L2)
        if not self.capture.isOpened():
            raise RuntimeError(f"could not open camera {self.camera_device}")
        self.capture.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
        self.capture.set(cv2.CAP_PROP_FRAME_WIDTH, self.frame_width)
        self.capture.set(cv2.CAP_PROP_FRAME_HEIGHT, self.frame_height)
        self.capture.set(cv2.CAP_PROP_FPS, self.fps)
        self.capture.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        actual_size = (
            int(self.capture.get(cv2.CAP_PROP_FRAME_WIDTH)),
            int(self.capture.get(cv2.CAP_PROP_FRAME_HEIGHT)),
        )
        if actual_size != requested_size:
            self.capture.release()
            raise RuntimeError(
                f"camera returned {actual_size}, expected calibrated size {requested_size}"
            )

        self.tf_broadcaster = TransformBroadcaster(self)
        self.status_publisher = self.create_publisher(
            String, "/external_calibration/tracker_status", 10
        )
        self.health_service = self.create_service(
            Trigger,
            "/external_calibration/tracker_ready",
            self._health_callback,
        )
        self.last_valid_monotonic: float | None = None
        self.last_error_px: float | None = None
        self.last_status = "no frame received"

        self.preview = None
        if self.show_preview:
            try:
                # Keep Qt optional for headless users of the tracker and its
                # calibration helpers (including the Android gateway).
                from .frame_preview import FramePreview

                self.preview = FramePreview(WINDOW_NAME)
            except Exception:
                self.capture.release()
                raise
        self.timer = self.create_timer(1.0 / self.fps, self._process_frame)
        self.get_logger().info(
            f"Tracking tag36h11 ID {self.tag_id}, size {self.tag_size_m:.3f} m, "
            f"from {self.camera_device}; publishing {self.camera_frame} -> "
            f"{self.tag_frame}"
        )

    def _string_parameter(self, name: str) -> str:
        return str(self.get_parameter(name).value)

    def _integer_parameter(self, name: str) -> int:
        return int(self.get_parameter(name).value)

    def _double_parameter(self, name: str) -> float:
        return float(self.get_parameter(name).value)

    def _current_health(self) -> tuple[bool, float | None]:
        if self.last_valid_monotonic is None:
            return False, None
        age = time.monotonic() - self.last_valid_monotonic
        return self.last_status == "tracking" and age <= self.max_age_s, age

    def _health_callback(self, _request, response):
        ready, age = self._current_health()
        response.success = ready
        response.message = json.dumps(
            {
                "ready": ready,
                "status": self.last_status,
                "detection_age_s": age,
                "reprojection_error_px": self.last_error_px,
            },
            separators=(",", ":"),
        )
        return response

    def _publish_status(self) -> None:
        ready, age = self._current_health()
        message = String()
        message.data = json.dumps(
            {
                "ready": ready,
                "status": self.last_status,
                "detection_age_s": age,
                "reprojection_error_px": self.last_error_px,
                "tag_id": self.tag_id,
                "tag_size_m": self.tag_size_m,
            },
            separators=(",", ":"),
        )
        self.status_publisher.publish(message)

    def _detect_requested_tag(self, frame: np.ndarray) -> np.ndarray:
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        corners, ids, _rejected = cv2.aruco.detectMarkers(
            gray,
            self.dictionary,
            parameters=self.detector_parameters,
        )
        detected_ids = [] if ids is None else ids.reshape(-1).astype(int).tolist()
        matches = [index for index, value in enumerate(detected_ids) if value == self.tag_id]
        if not matches:
            raise RuntimeError(
                f"tag {self.tag_id} not detected (visible IDs: {detected_ids})"
            )
        if len(matches) != 1:
            raise RuntimeError(f"tag {self.tag_id} was detected more than once")
        return np.asarray(corners[matches[0]], dtype=np.float64).reshape(4, 2)

    def _process_frame(self) -> None:
        # Pump events even when the camera fails to return a frame so the
        # preview can still be closed after a camera disconnect.
        if self.preview is not None and not self.preview.process_events():
            rclpy.try_shutdown()
            return
        success, frame = self.capture.read()
        if not success or frame is None:
            self.last_status = "camera frame read failed"
            self.last_error_px = None
            self._publish_status()
            return

        annotated = frame.copy() if self.show_preview else frame
        try:
            image_points = self._detect_requested_tag(frame)
            rotation_vector, translation, rotation_matrix, error_px = solve_tag_pose(
                image_points,
                self.camera_matrix,
                self.distortion,
                self.tag_size_m,
            )
            self.last_error_px = error_px
            if error_px > self.max_error_px:
                raise RuntimeError(
                    f"reprojection RMSE {error_px:.3f} px exceeds "
                    f"{self.max_error_px:.3f} px"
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
            self.last_valid_monotonic = time.monotonic()
            self.last_status = "tracking"

            if self.show_preview:
                cv2.aruco.drawDetectedMarkers(
                    annotated,
                    [image_points.astype(np.float32).reshape(1, 4, 2)],
                    np.array([[self.tag_id]], dtype=np.int32),
                )
                cv2.drawFrameAxes(
                    annotated,
                    self.camera_matrix,
                    self.distortion,
                    rotation_vector,
                    translation.reshape(3, 1),
                    self.axis_length_m,
                    4,
                )
        except RuntimeError as exc:
            self.last_status = str(exc)

        self._publish_status()
        if self.show_preview:
            ready, age = self._current_health()
            age_text = "none" if age is None else f"{age:.3f} s"
            lines = (
                f"tag36h11 ID {self.tag_id} | size {self.tag_size_m * 1000:.1f} mm",
                f"TF {self.camera_frame} -> {self.tag_frame}",
                f"ready={ready} | age={age_text} | {self.last_status}",
                "Press q or Esc to stop the tracker",
            )
            for index, line in enumerate(lines):
                cv2.putText(
                    annotated,
                    line,
                    (20, 38 + index * 34),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.72,
                    (0, 255, 0) if ready else (0, 0, 255),
                    2,
                    cv2.LINE_AA,
                )
            self.preview.show_frame(annotated)

    def destroy_node(self):
        self.capture.release()
        if self.preview is not None:
            self.preview.close()
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = None
    try:
        node = AprilTagTfTracker()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
