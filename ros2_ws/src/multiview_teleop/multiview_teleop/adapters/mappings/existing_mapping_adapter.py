from __future__ import annotations

import math
from dataclasses import dataclass
from pathlib import Path

import cv2
import numpy as np
import yaml

from ...domain.errors import ConfigurationError, MappingError
from ...domain.pose import normalize_quaternion


@dataclass(frozen=True, slots=True)
class MappingCalibration:
    camera_id: str
    width: int
    height: int
    camera_matrix: np.ndarray
    distortion: np.ndarray
    base_to_camera: np.ndarray


class ExistingMappingAdapter:
    """Wrap saved easy_handeye2 transforms and the existing OpenCV calibration.

    Pixels are undistorted into normalized optical-image coordinates. Points
    can then be converted between the robot base and camera optical frames so
    the application can apply screen-aligned translations at the current
    optical depth.
    """

    def __init__(self, calibrations: dict[str, MappingCalibration]) -> None:
        if not calibrations:
            raise ConfigurationError("at least one camera mapping is required")
        self._calibrations = dict(calibrations)

    @classmethod
    def from_files(
        cls,
        camera_configs: dict[str, tuple[int, int, Path, Path, str]],
        *,
        expected_base_frame: str,
        expected_tool_frame: str,
    ) -> "ExistingMappingAdapter":
        calibrations: dict[str, MappingCalibration] = {}
        for camera_id, values in camera_configs.items():
            width, height, intrinsics_path, handeye_path, optical_frame = values
            calibrations[camera_id] = _load_calibration(
                camera_id,
                width,
                height,
                intrinsics_path,
                handeye_path,
                expected_base_frame,
                expected_tool_frame,
                optical_frame,
            )
        return cls(calibrations)

    def pixel_to_normalized(
        self, camera_id: str, u: float, v: float
    ) -> tuple[float, float]:
        calibration = self._calibration(camera_id)
        if not all(math.isfinite(float(value)) for value in (u, v)):
            raise MappingError("pixel must be finite")
        if not (0.0 <= u < calibration.width and 0.0 <= v < calibration.height):
            raise MappingError("pixel is outside the calibrated image")

        source = np.array([[[float(u), float(v)]]], dtype=np.float64)
        normalized = cv2.undistortPoints(
            source, calibration.camera_matrix, calibration.distortion
        ).reshape(2)
        if not np.all(np.isfinite(normalized)):
            raise MappingError("pixel undistortion produced a non-finite point")
        return float(normalized[0]), float(normalized[1])

    def camera_orientation_in_base(self, camera_id: str) -> tuple[float, float, float, float]:
        """Return q_BC. The legacy `base_to_camera` field actually stores T_BC.

        Its columns map optical-camera vectors into base; point conversion above
        uses the inverse for base -> camera. Reflections are never quaternions.
        """
        from teleop_fps_external_calibration.geometry import rotation_matrix_to_quaternion_xyzw

        rotation = self._calibration(camera_id).base_to_camera[:3, :3]
        if not np.allclose(rotation.T @ rotation, np.eye(3), atol=1e-8) or not math.isclose(
            float(np.linalg.det(rotation)), 1.0, abs_tol=1e-8
        ):
            raise MappingError("camera calibration is not a proper rotation")
        return tuple(float(v) for v in rotation_matrix_to_quaternion_xyzw(rotation))

    def base_point_to_camera(
        self, camera_id: str, point: tuple[float, float, float]
    ) -> tuple[float, float, float]:
        calibration = self._calibration(camera_id)
        base_point = _finite_point(point)
        try:
            camera_from_base = np.linalg.inv(calibration.base_to_camera)
        except np.linalg.LinAlgError as exc:
            raise MappingError("camera calibration transform is singular") from exc
        return _point_tuple(transform_point(camera_from_base, base_point))

    def camera_point_to_base(
        self, camera_id: str, point: tuple[float, float, float]
    ) -> tuple[float, float, float]:
        calibration = self._calibration(camera_id)
        return _point_tuple(
            transform_point(calibration.base_to_camera, _finite_point(point))
        )

    def base_point_to_pixel(
        self, camera_id: str, point: tuple[float, float, float]
    ) -> tuple[float, float]:
        """Project a robot-base point into the calibrated, distorted image."""

        calibration = self._calibration(camera_id)
        camera_point = self.base_point_to_camera(camera_id, point)
        if camera_point[2] <= 1e-6:
            raise MappingError("point is behind the camera")
        projected, _jacobian = cv2.projectPoints(
            np.asarray([camera_point], dtype=np.float64),
            np.zeros(3, dtype=np.float64),
            np.zeros(3, dtype=np.float64),
            calibration.camera_matrix,
            calibration.distortion,
        )
        u, v = projected.reshape(2)
        if not np.all(np.isfinite((u, v))):
            raise MappingError("point projection produced a non-finite pixel")
        return float(u), float(v)

    def _calibration(self, camera_id: str) -> MappingCalibration:
        calibration = self._calibrations.get(camera_id)
        if calibration is None:
            raise MappingError(f"camera {camera_id!r} has no configured mapping")
        return calibration


def _load_calibration(
    camera_id: str,
    width: int,
    height: int,
    intrinsics_path: Path,
    handeye_path: Path,
    expected_base_frame: str,
    expected_tool_frame: str,
    expected_optical_frame: str,
) -> MappingCalibration:
    if not intrinsics_path.is_file():
        raise ConfigurationError(f"intrinsics file does not exist: {intrinsics_path}")
    if not handeye_path.is_file():
        raise ConfigurationError(f"hand-eye calibration does not exist: {handeye_path}")

    try:
        from teleop_fps_external_calibration.apriltag_tf_tracker import (
            load_intrinsics,
        )

        camera_matrix, distortion, calibrated_size = load_intrinsics(intrinsics_path)
    except (FileNotFoundError, RuntimeError, ModuleNotFoundError) as exc:
        raise ConfigurationError(
            f"could not load existing intrinsic calibration {intrinsics_path}: {exc}"
        ) from exc
    calibrated_width, calibrated_height = calibrated_size
    camera_matrix = _camera_matrix_for_capture_size(
        camera_id,
        camera_matrix,
        (calibrated_width, calibrated_height),
        (width, height),
    )

    with handeye_path.open("r", encoding="utf-8") as stream:
        document = yaml.safe_load(stream)
    try:
        parameters = document["parameters"]
        if str(parameters["calibration_type"]) != "eye_on_base":
            raise ValueError("calibration must be eye_on_base")
        if str(parameters["robot_base_frame"]) != expected_base_frame:
            raise ValueError(
                "calibration base frame does not match the active robot profile"
            )
        if str(parameters["robot_effector_frame"]) != expected_tool_frame:
            raise ValueError(
                "calibration effector frame does not match the active robot profile"
            )
        if str(parameters["tracking_base_frame"]) != expected_optical_frame:
            raise ValueError(
                "calibration camera frame does not match the active camera profile"
            )
        transform_document = document["transform"]
        translation = transform_document["translation"]
        rotation = transform_document["rotation"]
        quaternion = (
            float(rotation["x"]),
            float(rotation["y"]),
            float(rotation["z"]),
            float(rotation["w"]),
        )
        base_to_camera = np.eye(4, dtype=float)
        base_to_camera[:3, :3] = quat_to_matrix(quaternion)
        base_to_camera[:3, 3] = (
            float(translation["x"]),
            float(translation["y"]),
            float(translation["z"]),
        )
    except (KeyError, TypeError, ValueError) as exc:
        raise ConfigurationError(f"invalid easy_handeye2 calibration: {handeye_path}") from exc
    if not np.all(np.isfinite(base_to_camera)):
        raise ConfigurationError(f"non-finite transform in {handeye_path}")
    return MappingCalibration(
        camera_id=camera_id,
        width=width,
        height=height,
        camera_matrix=camera_matrix,
        distortion=np.asarray(distortion, dtype=np.float64),
        base_to_camera=base_to_camera,
    )


def _camera_matrix_for_capture_size(
    camera_id: str,
    camera_matrix: np.ndarray,
    calibrated_size: tuple[int, int],
    capture_size: tuple[int, int],
) -> np.ndarray:
    """Scale intrinsics for an equal-aspect-ratio camera capture mode."""

    calibrated_width, calibrated_height = calibrated_size
    capture_width, capture_height = capture_size
    matrix = np.asarray(camera_matrix, dtype=np.float64).copy()
    if calibrated_size == capture_size:
        return matrix

    scale_x = float(capture_width) / float(calibrated_width)
    scale_y = float(capture_height) / float(calibrated_height)
    if not math.isclose(scale_x, scale_y, rel_tol=1e-6, abs_tol=1e-9):
        raise ConfigurationError(
            f"camera {camera_id} profile is {capture_width}x{capture_height}, but "
            f"calibration is {calibrated_width}x{calibrated_height}; capture and "
            "calibration aspect ratios must match"
        )

    matrix[0, :] *= scale_x
    matrix[1, :] *= scale_y
    return matrix


def transform_point(transform: np.ndarray, point: tuple[float, float, float]) -> np.ndarray:
    matrix = np.asarray(transform, dtype=float)
    vector = np.asarray((*point, 1.0), dtype=float)
    return (matrix @ vector)[:3]


def _finite_point(point: tuple[float, float, float]) -> tuple[float, float, float]:
    if len(point) != 3 or not all(math.isfinite(float(value)) for value in point):
        raise MappingError("point must contain three finite coordinates")
    return float(point[0]), float(point[1]), float(point[2])


def _point_tuple(point: np.ndarray) -> tuple[float, float, float]:
    if not np.all(np.isfinite(point)):
        raise MappingError("coordinate transform produced a non-finite point")
    return float(point[0]), float(point[1]), float(point[2])


def quat_to_matrix(
    quaternion_xyzw: tuple[float, float, float, float],
) -> np.ndarray:
    x, y, z, w = normalize_quaternion(quaternion_xyzw)
    return np.array(
        [
            [
                1.0 - 2.0 * (y * y + z * z),
                2.0 * (x * y - z * w),
                2.0 * (x * z + y * w),
            ],
            [
                2.0 * (x * y + z * w),
                1.0 - 2.0 * (x * x + z * z),
                2.0 * (y * z - x * w),
            ],
            [
                2.0 * (x * z - y * w),
                2.0 * (y * z + x * w),
                1.0 - 2.0 * (x * x + y * y),
            ],
        ],
        dtype=float,
    )
