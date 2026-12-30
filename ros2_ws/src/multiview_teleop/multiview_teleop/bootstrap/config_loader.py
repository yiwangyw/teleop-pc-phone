from __future__ import annotations

import math
import os
from collections.abc import Mapping
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Any

from ezgripper_description.paths import project_path

import yaml

from ..application.input_controller import InputKeyBindings
from ..domain.camera import CameraDescriptor
from ..domain.errors import ConfigurationError
from ..domain.joint import JointDescriptor
from ..domain.robot import RobotCapabilities, RobotDescriptor, WorkspaceLimits


@dataclass(frozen=True, slots=True)
class UISettings:
    minimum_width: int
    minimum_height: int
    joint_history_seconds: float
    joint_plot_update_hz: float
    camera_render_hz: float


@dataclass(frozen=True, slots=True)
class ControlSettings:
    z_step_m: float
    mouse_xy_deadband_px: float
    mouse_xy_filter_alpha: float
    velocity_scale: float
    rotation_step_deg: float
    rotation_speed_scale: float
    rotation_update_hz: float
    rotation_frame: str


@dataclass(frozen=True, slots=True)
class CartesianTeleopSettings:
    input_target_topic: str
    servo_pose_topic: str
    servo_node: str
    joint_state_topic: str
    robot_program_running_topic: str
    speed_slider_service: str
    gripper_open_service: str
    gripper_close_service: str
    tcp_frame_valid_topic: str
    base_frame: str
    tip_link: str
    input_sample_hz: float
    reference_rate: float
    pose_update_hz: float
    rolling_window_size: int
    target_buffer_delay: float
    catchup_enter_delay: float
    catchup_exit_delay: float
    maximum_command_age: float
    max_position_lead: float
    max_orientation_lead: float
    catchup_rate: float
    joint_state_timeout_s: float
    require_command_subscriber: bool


@dataclass(frozen=True, slots=True)
class CameraCalibrationPaths:
    camera_id: str
    optical_frame: str
    intrinsics_file: Path
    handeye_calibration_file: Path


@dataclass(frozen=True, slots=True)
class LoadedConfiguration:
    application_file: Path
    cartesian_teleop_file: Path
    active_robot_profile: str
    active_camera_profile: str
    ui: UISettings
    control: ControlSettings
    cartesian: CartesianTeleopSettings
    keys: InputKeyBindings
    robot: RobotDescriptor
    robot_settings: Mapping[str, Any]
    cameras: tuple[CameraDescriptor, ...]
    camera_calibrations: tuple[CameraCalibrationPaths, ...]


def load_configuration(
    application_file: str | Path,
    cartesian_teleop_file: str | Path | None = None,
) -> LoadedConfiguration:
    application_path = Path(application_file).expanduser().resolve()
    application = _load_yaml(application_path)
    active_robot = _required_string(application, "active_robot_profile")
    active_camera = _required_string(application, "active_camera_profile")
    config_directory = application_path.parent
    if cartesian_teleop_file is None:
        cartesian_path = _resolve_path(
            config_directory,
            _required_string(application, "cartesian_teleop_config"),
        )
    else:
        cartesian_path = Path(cartesian_teleop_file).expanduser().resolve()
    cartesian = _load_cartesian_teleop(_load_yaml(cartesian_path))
    robot_path = _profile_path(config_directory, "robots", active_robot)
    camera_path = _profile_path(config_directory, "cameras", active_camera)
    robot_document = _load_yaml(robot_path)
    camera_document = _load_yaml(camera_path)

    ui_document = _mapping(application, "ui")
    ui = UISettings(
        minimum_width=_positive_int(ui_document, "minimum_width"),
        minimum_height=_positive_int(ui_document, "minimum_height"),
        joint_history_seconds=_positive_float(ui_document, "joint_history_seconds"),
        joint_plot_update_hz=_positive_float(ui_document, "joint_plot_update_hz"),
        camera_render_hz=_positive_float_default(ui_document, "camera_render_hz", 30.0),
    )
    control_document = _mapping(application, "control")
    rotation_frame = _required_string(control_document, "rotation_frame")
    if rotation_frame not in {"tool", "view"}:
        raise ConfigurationError("control.rotation_frame must be 'tool' or 'view'")
    mouse_xy_filter_alpha = _positive_float(
        control_document, "mouse_xy_filter_alpha"
    )
    if mouse_xy_filter_alpha > 1.0:
        raise ConfigurationError("mouse_xy_filter_alpha must be within (0, 1]")
    control = ControlSettings(
        z_step_m=_positive_float(control_document, "z_step_m"),
        mouse_xy_deadband_px=_nonnegative_float(
            control_document, "mouse_xy_deadband_px"
        ),
        mouse_xy_filter_alpha=mouse_xy_filter_alpha,
        velocity_scale=_bounded_float(
            control_document, "velocity_scale", minimum=0.05, maximum=1.0
        ),
        rotation_step_deg=_positive_float(control_document, "rotation_step_deg"),
        rotation_speed_scale=_positive_float(
            control_document, "rotation_speed_scale"
        ),
        rotation_update_hz=_positive_float(control_document, "rotation_update_hz"),
        rotation_frame=rotation_frame,
    )
    keys_document = _mapping(application, "keys")
    keys = InputKeyBindings(
        roll_negative=_required_string(keys_document, "roll_negative"),
        roll_positive=_required_string(keys_document, "roll_positive"),
        pitch_positive=_required_string(keys_document, "pitch_positive"),
        pitch_negative=_required_string(keys_document, "pitch_negative"),
        yaw_negative=_required_string(keys_document, "yaw_negative"),
        yaw_positive=_required_string(keys_document, "yaw_positive"),
        gripper_close=_required_string(keys_document, "gripper_close"),
        gripper_open=_required_string(keys_document, "gripper_open"),
    )
    robot, robot_settings = _load_robot(robot_document, cartesian)
    cameras, calibration_paths = _load_cameras(camera_document, camera_path.parent)
    roles = {camera.role for camera in cameras}
    if roles != {"front", "top", "side"}:
        raise ConfigurationError(
            "camera profile must contain exactly front, top, and side roles"
        )
    return LoadedConfiguration(
        application_file=application_path,
        cartesian_teleop_file=cartesian_path,
        active_robot_profile=active_robot,
        active_camera_profile=active_camera,
        ui=ui,
        control=control,
        cartesian=cartesian,
        keys=keys,
        robot=robot,
        robot_settings=robot_settings,
        cameras=cameras,
        camera_calibrations=calibration_paths,
    )


def _load_robot(
    document: Mapping[str, Any],
    cartesian: CartesianTeleopSettings,
) -> tuple[RobotDescriptor, Mapping[str, Any]]:
    capabilities_document = _mapping(document, "capabilities")
    capabilities = RobotCapabilities(
        target_pose_command=_required_bool(capabilities_document, "target_pose_command"),
        hold=_required_bool(capabilities_document, "hold"),
        clear_pending_commands=_required_bool(
            capabilities_document, "clear_pending_commands"
        ),
        speed_scale=_required_bool(capabilities_document, "speed_scale"),
        joint_telemetry=_required_bool(capabilities_document, "joint_telemetry"),
    )
    joints_value = document.get("joints")
    if not isinstance(joints_value, list) or not joints_value:
        raise ConfigurationError("robot profile joints must be a non-empty list")
    joints = tuple(
        JointDescriptor(
            name=_required_string(_as_mapping(value, "joint"), "name"),
            display_name=_required_string(_as_mapping(value, "joint"), "display_name"),
            position_min=_finite_float(_as_mapping(value, "joint"), "position_min"),
            position_max=_finite_float(_as_mapping(value, "joint"), "position_max"),
        )
        for value in joints_value
    )
    workspace_document = _mapping(document, "workspace")
    x_min, x_max = _range(workspace_document, "x")
    y_min, y_max = _range(workspace_document, "y")
    z_min, z_max = _range(workspace_document, "z")
    descriptor = RobotDescriptor(
        robot_id=_required_string(document, "robot_id"),
        display_name=_required_string(document, "display_name"),
        backend_name=_required_string(document, "backend"),
        base_frame=cartesian.base_frame,
        tool_frame=cartesian.tip_link,
        joints=joints,
        capabilities=capabilities,
        workspace=WorkspaceLimits(x_min, x_max, y_min, y_max, z_min, z_max),
        orientation_representation=_required_string(
            document, "orientation_representation"
        ),
    )
    return descriptor, asdict(cartesian)


def _load_cartesian_teleop(
    document: Mapping[str, Any],
) -> CartesianTeleopSettings:
    node = _mapping(document, "cartesian_teleop")
    parameters = _mapping(node, "ros__parameters")
    window_size = _positive_int(parameters, "rolling_window_size")
    if window_size < 2:
        raise ConfigurationError("rolling_window_size must be at least two")
    target_delay = _positive_float(parameters, "target_buffer_delay")
    catchup_enter = _positive_float(parameters, "catchup_enter_delay")
    catchup_exit = _positive_float(parameters, "catchup_exit_delay")
    maximum_age = _positive_float(parameters, "maximum_command_age")
    catchup_rate = _positive_float(parameters, "catchup_rate")
    if catchup_exit >= catchup_enter:
        raise ConfigurationError(
            "catchup_exit_delay must be lower than catchup_enter_delay"
        )
    if target_delay > catchup_enter:
        raise ConfigurationError(
            "target_buffer_delay must not exceed catchup_enter_delay"
        )
    if maximum_age <= catchup_enter:
        raise ConfigurationError(
            "maximum_command_age must exceed catchup_enter_delay"
        )
    if catchup_rate < 1.0:
        raise ConfigurationError("catchup_rate must be at least 1.0")
    return CartesianTeleopSettings(
        input_target_topic=_required_string(parameters, "input_target_topic"),
        servo_pose_topic=_required_string(parameters, "servo_pose_topic"),
        servo_node=_required_string(parameters, "servo_node"),
        joint_state_topic=_required_string(parameters, "joint_state_topic"),
        robot_program_running_topic=_required_string(
            parameters, "robot_program_running_topic"
        ),
        speed_slider_service=_required_string(parameters, "speed_slider_service"),
        gripper_open_service=_required_string(parameters, "gripper_open_service"),
        gripper_close_service=_required_string(parameters, "gripper_close_service"),
        tcp_frame_valid_topic=_required_string(parameters, "tcp_frame_valid_topic"),
        base_frame=_required_string(parameters, "base_frame"),
        tip_link=_required_string(parameters, "tip_link"),
        input_sample_hz=_positive_float(parameters, "input_sample_hz"),
        reference_rate=_positive_float(parameters, "reference_rate"),
        pose_update_hz=_positive_float(parameters, "pose_update_hz"),
        rolling_window_size=window_size,
        target_buffer_delay=target_delay,
        catchup_enter_delay=catchup_enter,
        catchup_exit_delay=catchup_exit,
        maximum_command_age=maximum_age,
        max_position_lead=_positive_float(parameters, "max_position_lead"),
        max_orientation_lead=_positive_float(parameters, "max_orientation_lead"),
        catchup_rate=catchup_rate,
        joint_state_timeout_s=_positive_float(parameters, "joint_state_timeout_s"),
        require_command_subscriber=_required_bool(
            parameters, "require_command_subscriber"
        ),
    )


def _load_cameras(
    document: Mapping[str, Any], profile_directory: Path
) -> tuple[tuple[CameraDescriptor, ...], tuple[CameraCalibrationPaths, ...]]:
    values = document.get("cameras")
    if not isinstance(values, list) or not values:
        raise ConfigurationError("camera profile cameras must be a non-empty list")
    descriptors: list[CameraDescriptor] = []
    calibrations: list[CameraCalibrationPaths] = []
    for value in values:
        camera = _as_mapping(value, "camera")
        camera_id = _required_string(camera, "camera_id")
        descriptors.append(
            CameraDescriptor(
                camera_id=camera_id,
                role=_required_string(camera, "role").lower(),
                device=os.getenv(
                    f"TELEOP_CAMERA_{camera_id.upper()}", _required_string(camera, "device")
                ),
                width=_positive_int(camera, "width"),
                height=_positive_int(camera, "height"),
                fps=_positive_float(camera, "fps"),
            )
        )
        calibrations.append(
            CameraCalibrationPaths(
                camera_id=camera_id,
                optical_frame=_required_string(camera, "optical_frame"),
                intrinsics_file=_resolve_path(
                    profile_directory, _required_string(camera, "intrinsics_file")
                ),
                handeye_calibration_file=_resolve_path(
                    profile_directory,
                    _required_string(camera, "handeye_calibration_file"),
                ),
            )
        )
    camera_ids = tuple(camera.camera_id for camera in descriptors)
    if len(set(camera_ids)) != len(camera_ids):
        raise ConfigurationError("camera IDs must be unique")
    return tuple(descriptors), tuple(calibrations)


def _load_yaml(path: Path) -> Mapping[str, Any]:
    if not path.is_file():
        raise ConfigurationError(f"configuration file does not exist: {path}")
    with path.open("r", encoding="utf-8") as stream:
        value = yaml.safe_load(stream)
    if not isinstance(value, Mapping):
        raise ConfigurationError(f"configuration root must be a mapping: {path}")
    return value


def _profile_path(directory: Path, kind: str, name: str) -> Path:
    if Path(name).name != name:
        raise ConfigurationError(f"invalid {kind} profile name: {name!r}")
    return (directory / kind / f"{name}.yaml").resolve()


def _mapping(document: Mapping[str, Any], key: str) -> Mapping[str, Any]:
    return _as_mapping(document.get(key), key)


def _as_mapping(value: Any, label: str) -> Mapping[str, Any]:
    if not isinstance(value, Mapping):
        raise ConfigurationError(f"{label} must be a mapping")
    return value


def _required_string(document: Mapping[str, Any], key: str) -> str:
    value = document.get(key)
    if not isinstance(value, str) or not value.strip():
        raise ConfigurationError(f"{key} must be a non-empty string")
    return value.strip()


def _required_bool(document: Mapping[str, Any], key: str) -> bool:
    value = document.get(key)
    if not isinstance(value, bool):
        raise ConfigurationError(f"{key} must be a boolean")
    return value


def _finite_float(document: Mapping[str, Any], key: str) -> float:
    value = document.get(key)
    if isinstance(value, bool):
        raise ConfigurationError(f"{key} must be a finite number")
    try:
        result = float(value)
    except (TypeError, ValueError) as exc:
        raise ConfigurationError(f"{key} must be a finite number") from exc
    if not math.isfinite(result):
        raise ConfigurationError(f"{key} must be a finite number")
    return result


def _positive_float(document: Mapping[str, Any], key: str) -> float:
    result = _finite_float(document, key)
    if result <= 0.0:
        raise ConfigurationError(f"{key} must be positive")
    return result


def _nonnegative_float(document: Mapping[str, Any], key: str) -> float:
    result = _finite_float(document, key)
    if result < 0.0:
        raise ConfigurationError(f"{key} must be non-negative")
    return result


def _positive_float_default(
    document: Mapping[str, Any], key: str, default: float
) -> float:
    if key not in document:
        return default
    return _positive_float(document, key)


def _bounded_float(
    document: Mapping[str, Any], key: str, *, minimum: float, maximum: float
) -> float:
    result = _finite_float(document, key)
    if not minimum <= result <= maximum:
        raise ConfigurationError(f"{key} must be within [{minimum}, {maximum}]")
    return result


def _positive_int(document: Mapping[str, Any], key: str) -> int:
    value = document.get(key)
    if isinstance(value, bool) or not isinstance(value, int) or value <= 0:
        raise ConfigurationError(f"{key} must be a positive integer")
    return value


def _positive_int_default(document: Mapping[str, Any], key: str, default: int) -> int:
    if key not in document:
        return default
    return _positive_int(document, key)


def _nonnegative_int(document: Mapping[str, Any], key: str) -> int:
    value = document.get(key)
    if isinstance(value, bool) or not isinstance(value, int) or value < 0:
        raise ConfigurationError(f"{key} must be a non-negative integer")
    return value


def _range(document: Mapping[str, Any], key: str) -> tuple[float, float]:
    value = document.get(key)
    if not isinstance(value, list) or len(value) != 2:
        raise ConfigurationError(f"workspace.{key} must contain [min, max]")
    try:
        lower, upper = float(value[0]), float(value[1])
    except (TypeError, ValueError) as exc:
        raise ConfigurationError(
            f"workspace.{key} must be a finite ordered range"
        ) from exc
    if not math.isfinite(lower) or not math.isfinite(upper) or lower >= upper:
        raise ConfigurationError(f"workspace.{key} must be a finite ordered range")
    return lower, upper


def _resolve_path(parent: Path, value: str) -> Path:
    path = project_path(value)
    return path.resolve() if path.is_absolute() else (parent / path).resolve()
