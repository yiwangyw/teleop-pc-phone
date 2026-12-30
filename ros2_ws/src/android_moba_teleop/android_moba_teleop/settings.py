from __future__ import annotations

import math
from dataclasses import dataclass, replace
from pathlib import Path
from typing import Any

from ezgripper_description.paths import project_path

import yaml


@dataclass(frozen=True, slots=True)
class ServerSettings:
    bind_host: str
    port: int
    certificate_file: Path
    private_key_file: Path
    auth_token_file: Path
    heartbeat_timeout_s: float
    max_message_bytes: int
    feedback_hz: float


@dataclass(frozen=True, slots=True)
class PhoneCameraSettings:
    physical_camera_id: str
    width: int
    height: int
    optical_frame: str
    intrinsics_file: Path
    handeye_calibration_file: Path
    display_rotation_degrees_cw: int = 0

    def __post_init__(self) -> None:
        if (
            type(self.display_rotation_degrees_cw) is not int
            or self.display_rotation_degrees_cw not in (0, 90, 180, 270)
        ):
            raise ValueError("display_rotation_degrees_cw must be 0, 90, 180, or 270")


@dataclass(frozen=True, slots=True)
class ControlSettings:
    depth_speed_m_s: float
    pitch_speed_rad_s: float = 0.436332313
    yaw_speed_rad_s: float = 0.436332313
    roll_sensitivity: float = 1.0
    pitch_sign: int = -1
    yaw_sign: int = 1
    roll_sign: int = 1
    roll_axis: tuple[float, float, float] = (0.0, 0.0, 1.0)
    max_increment_rad: float = 0.0349066
    max_angular_speed_rad_s: float = 1.0
    pause_reset_s: float = 0.10
    input_timeout_s: float = 0.5

    def __post_init__(self) -> None:
        for name in (
            "depth_speed_m_s", "pitch_speed_rad_s", "yaw_speed_rad_s",
            "roll_sensitivity", "max_increment_rad", "max_angular_speed_rad_s",
            "pause_reset_s", "input_timeout_s",
        ):
            value = getattr(self, name)
            if (
                isinstance(value, bool) or not isinstance(value, (int, float))
                or not math.isfinite(value) or value <= 0
            ):
                raise ValueError(f"{name} must be finite and positive")
        for name in ("pitch_speed_rad_s", "yaw_speed_rad_s", "max_angular_speed_rad_s"):
            if getattr(self, name) > 1.0:
                raise ValueError(f"{name} must not exceed 1.0 rad/s")
        for name in ("pitch_sign", "yaw_sign", "roll_sign"):
            if type(getattr(self, name)) is not int or getattr(self, name) not in (-1, 1):
                raise ValueError(f"{name} must be -1 or +1")
        if self.max_increment_rad > 0.1 or self.pause_reset_s > 0.25:
            raise ValueError("max_increment_rad must be <= 0.1 and pause_reset_s <= 0.25")
        if not self.pause_reset_s < self.input_timeout_s <= 1.0:
            raise ValueError("input_timeout_s must exceed pause_reset_s and be <= 1.0")
        if not isinstance(self.roll_axis, (tuple, list)) or len(self.roll_axis) != 3:
            raise ValueError("roll_axis must contain three finite numbers")
        if any(
            isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v)
            for v in self.roll_axis
        ):
            raise ValueError("roll_axis must contain three finite numbers")
        norm = math.hypot(*self.roll_axis)
        if not math.isfinite(norm) or norm <= 1e-12:
            raise ValueError("roll_axis must have a finite nonzero length")
        object.__setattr__(self, "roll_axis", tuple(v / norm for v in self.roll_axis))


@dataclass(frozen=True, slots=True)
class AndroidTeleopSettings:
    source_file: Path
    multiview_application_file: Path
    server: ServerSettings
    camera: PhoneCameraSettings
    control: ControlSettings


def load_settings(path: str | Path) -> AndroidTeleopSettings:
    source = Path(path).expanduser().resolve()
    try:
        with source.open("r", encoding="utf-8") as stream:
            document = yaml.safe_load(stream)
    except (OSError, yaml.YAMLError) as exc:
        raise ValueError(f"could not load Android teleop configuration {source}: {exc}") from exc
    root = _mapping(document, "root")
    server = _mapping(root.get("server"), "server")
    camera = _mapping(root.get("phone_camera"), "phone_camera")
    control = _mapping(root.get("control"), "control")
    return AndroidTeleopSettings(
        source_file=source,
        multiview_application_file=_path(root, "multiview_application_file", source.parent),
        server=ServerSettings(
            bind_host=_string(server, "bind_host"),
            port=_integer(server, "port", 1, 65535),
            certificate_file=_path(server, "certificate_file", source.parent),
            private_key_file=_path(server, "private_key_file", source.parent),
            auth_token_file=_path(server, "auth_token_file", source.parent),
            heartbeat_timeout_s=_positive_float(server, "heartbeat_timeout_s"),
            max_message_bytes=_integer(server, "max_message_bytes", 1024, 16 * 1024 * 1024),
            feedback_hz=_positive_float(server, "feedback_hz"),
        ),
        camera=PhoneCameraSettings(
            physical_camera_id=_string(camera, "physical_camera_id"),
            width=_integer(camera, "width", 1, 16384),
            height=_integer(camera, "height", 1, 16384),
            optical_frame=_string(camera, "optical_frame"),
            intrinsics_file=_path(camera, "intrinsics_file", source.parent),
            handeye_calibration_file=_path(
                camera, "handeye_calibration_file", source.parent
            ),
            display_rotation_degrees_cw=camera.get("display_rotation_degrees_cw", 0),
        ),
        control=ControlSettings(**control),
    )


def read_secret(path: Path) -> str:
    try:
        value = path.read_text(encoding="utf-8").strip()
    except OSError as exc:
        raise ValueError(f"could not read secret file {path}: {exc}") from exc
    if len(value) < 32:
        raise ValueError(f"secret file {path} must contain at least 32 characters")
    return value


def require_runtime_files(settings: AndroidTeleopSettings) -> None:
    files = (
        settings.server.certificate_file,
        settings.server.private_key_file,
        settings.server.auth_token_file,
        settings.camera.intrinsics_file,
        settings.camera.handeye_calibration_file,
    )
    missing = [str(path) for path in files if not path.is_file()]
    if missing:
        raise ValueError("required runtime files are missing: " + ", ".join(missing))


def use_calibrated_image_size(
    settings: AndroidTeleopSettings,
) -> AndroidTeleopSettings:
    """Return runtime settings whose image size comes from the intrinsics file."""

    try:
        import cv2
    except ModuleNotFoundError as exc:
        raise ValueError("OpenCV is required to read phone camera intrinsics") from exc

    path = settings.camera.intrinsics_file
    storage = cv2.FileStorage(str(path), cv2.FILE_STORAGE_READ)
    if not storage.isOpened():
        raise ValueError(f"OpenCV could not open phone camera intrinsics {path}")
    try:
        width = int(storage.getNode("image_width").real())
        height = int(storage.getNode("image_height").real())
    finally:
        storage.release()
    if not 1 <= width <= 16384 or not 1 <= height <= 16384:
        raise ValueError(f"phone camera intrinsics {path} contain an invalid image size")
    return replace(
        settings,
        camera=replace(settings.camera, width=width, height=height),
    )


def _mapping(value: Any, name: str) -> dict[str, Any]:
    if not isinstance(value, dict):
        raise ValueError(f"{name} must be a mapping")
    return value


def _string(document: dict[str, Any], key: str) -> str:
    value = document.get(key)
    if not isinstance(value, str) or not value.strip():
        raise ValueError(f"{key} must be a non-empty string")
    return value.strip()


def _integer(document: dict[str, Any], key: str, minimum: int, maximum: int) -> int:
    value = document.get(key)
    if isinstance(value, bool) or not isinstance(value, int) or not minimum <= value <= maximum:
        raise ValueError(f"{key} must be an integer in [{minimum}, {maximum}]")
    return value


def _positive_float(document: dict[str, Any], key: str) -> float:
    try:
        value = float(document[key])
    except (KeyError, TypeError, ValueError) as exc:
        raise ValueError(f"{key} must be finite and positive") from exc
    if not math.isfinite(value) or value <= 0.0:
        raise ValueError(f"{key} must be finite and positive")
    return value


def _path(document: dict[str, Any], key: str, base: Path) -> Path:
    value = project_path(_string(document, key))
    return (base / value).resolve() if not value.is_absolute() else value.resolve()
