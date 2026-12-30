from __future__ import annotations

import logging
import math
from dataclasses import dataclass

from ..domain.command import CommandResult
from ..domain.pose import normalize_quaternion
from .system_state_store import SystemStateStore
from .teleop_session import TeleopSession


@dataclass(frozen=True, slots=True)
class InputKeyBindings:
    roll_negative: str
    roll_positive: str
    pitch_positive: str
    pitch_negative: str
    yaw_negative: str
    yaw_positive: str
    gripper_close: str = "SPACE"
    gripper_open: str = "TAB"

    def __post_init__(self) -> None:
        values = tuple(
            value.strip().upper()
            for value in (
                self.roll_negative,
                self.roll_positive,
                self.pitch_positive,
                self.pitch_negative,
                self.yaw_negative,
                self.yaw_positive,
            )
        )
        if len(set(values)) != len(values) or any(len(value) != 1 for value in values):
            raise ValueError("rotation key bindings must be six unique single characters")
        gripper_keys = tuple(
            _normalize_key(value) for value in (self.gripper_close, self.gripper_open)
        )
        if any(
            key not in {"SPACE", "TAB"} and len(key) != 1 for key in gripper_keys
        ):
            raise ValueError("gripper bindings must be SPACE, TAB, or one character")
        if len(set((*values, *gripper_keys))) != len(values) + len(gripper_keys):
            raise ValueError("all rotation and gripper bindings must be unique")


class InputController:
    """Validates UI input and translates it into TeleopSession operations."""

    def __init__(
        self,
        session: TeleopSession,
        system_store: SystemStateStore,
        bindings: InputKeyBindings,
        *,
        z_step_m: float,
        mouse_xy_deadband_px: float,
        mouse_xy_filter_alpha: float,
        rotation_step_deg: float,
        rotation_speed_scale: float,
        preserve_drag_target_orientation: bool = False,
        rotation_view_quaternion: tuple[float, float, float, float] | None = None,
        active_camera_id: str = "front",
        control_camera_views: dict[str, tuple[float, float, float, float] | None] | None = None,
    ) -> None:
        increments = (z_step_m, rotation_step_deg, rotation_speed_scale)
        if not all(math.isfinite(value) and value > 0.0 for value in increments):
            raise ValueError("input increments must be positive")
        if not math.isfinite(mouse_xy_deadband_px) or mouse_xy_deadband_px < 0.0:
            raise ValueError("mouse XY deadband must be non-negative")
        if (
            not math.isfinite(mouse_xy_filter_alpha)
            or not 0.0 < mouse_xy_filter_alpha <= 1.0
        ):
            raise ValueError("mouse XY filter alpha must be within (0, 1]")
        self._session = session
        self._rotation_view_quaternion = (
            normalize_quaternion(rotation_view_quaternion)
            if rotation_view_quaternion is not None else None
        )
        self._control_camera_views = {
            camera_id: normalize_quaternion(view) if view is not None else None
            for camera_id, view in (
                control_camera_views if control_camera_views is not None
                else {active_camera_id: self._rotation_view_quaternion}
            ).items()
        }
        if active_camera_id not in self._control_camera_views:
            raise ValueError("active camera must have a configured control view")
        self._active_camera_id = active_camera_id
        self._rotation_view_quaternion = self._control_camera_views[active_camera_id]
        self._preserve_drag_target_orientation = preserve_drag_target_orientation
        self._system_store = system_store
        self._bindings = {
            _normalize_key(bindings.roll_negative): ("roll", -1.0),
            _normalize_key(bindings.roll_positive): ("roll", 1.0),
            _normalize_key(bindings.pitch_positive): ("pitch", 1.0),
            _normalize_key(bindings.pitch_negative): ("pitch", -1.0),
            _normalize_key(bindings.yaw_negative): ("yaw", -1.0),
            _normalize_key(bindings.yaw_positive): ("yaw", 1.0),
        }
        self._gripper_bindings = {
            _normalize_key(bindings.gripper_close): self._session.close_gripper,
            _normalize_key(bindings.gripper_open): self._session.open_gripper,
        }
        self._z_step_m = float(z_step_m)
        self._mouse_xy_deadband_px = float(mouse_xy_deadband_px)
        self._mouse_xy_filter_alpha = float(mouse_xy_filter_alpha)
        self._filtered_mouse_xy: tuple[float, float] | None = None
        self._rotation_step_rad = (
            math.radians(float(rotation_step_deg)) * float(rotation_speed_scale)
        )
        self._pressed_keys: set[str] = set()
        self._pressed_gripper_keys: set[str] = set()
        self._dragging = False
        self._main_focused = False
        self._accepting_input = True
        self._logger = logging.getLogger(__name__)

    @property
    def active_camera_id(self) -> str:
        return self._active_camera_id

    def select_main_camera(self, camera_id: str) -> CommandResult:
        if not self._accepting_input:
            return CommandResult.rejected("disabled", "application is shutting down")
        if camera_id not in self._control_camera_views:
            return CommandResult.rejected("mapping_rejected", "camera is not a configured control view")
        if camera_id == self._active_camera_id:
            return CommandResult.accepted_result("main_view_unchanged")
        self.end_drag()
        self.set_main_focus(False)
        self._system_store.set_main_pixel(None)
        result = self._session.reset_for_view_change()
        if not result.accepted:
            return result
        self._active_camera_id = camera_id
        self._rotation_view_quaternion = self._control_camera_views[camera_id]
        result = CommandResult.accepted_result("main_view_changed", camera_id)
        self._system_store.update_command_result(result)
        return result

    def set_main_focus(self, focused: bool) -> None:
        self._main_focused = bool(focused)
        if not focused:
            self._pressed_keys.clear()
            self._pressed_gripper_keys.clear()

    def set_front_focus(self, focused: bool) -> None:
        """Compatibility for the fixed-camera phone presentation."""
        self.set_main_focus(focused)

    def begin_drag(self, u: float, v: float, width: int, height: int) -> None:
        if not self._accepting_input or not self._valid_pixel(u, v, width, height):
            return
        self._main_focused = True
        if self._preserve_drag_target_orientation:
            result = self._session.begin_xy_drag(self._active_camera_id, u, v, preserve_target_orientation=True)
        else:
            result = self._session.begin_xy_drag(self._active_camera_id, u, v)
        self._dragging = result.accepted
        self._filtered_mouse_xy = (float(u), float(v)) if result.accepted else None

    def drag_to(
        self, u: float, v: float, width: int, height: int
    ) -> CommandResult | None:
        if not self._accepting_input or not self._dragging:
            return None
        if not self._valid_pixel(u, v, width, height):
            return None
        self._system_store.set_main_pixel((u, v))
        previous = self._filtered_mouse_xy
        if previous is None:
            previous = (float(u), float(v))
            self._filtered_mouse_xy = previous
        delta_u = float(u) - previous[0]
        delta_v = float(v) - previous[1]
        if math.hypot(delta_u, delta_v) <= self._mouse_xy_deadband_px:
            return None
        alpha = self._mouse_xy_filter_alpha
        filtered = (
            previous[0] + alpha * delta_u,
            previous[1] + alpha * delta_v,
        )
        self._filtered_mouse_xy = filtered
        return self._session.update_xy(self._active_camera_id, filtered[0], filtered[1])

    def end_drag(self) -> None:
        self._dragging = False
        self._filtered_mouse_xy = None
        self._session.end_xy_drag()

    def pointer_moved(self, u: float, v: float, width: int, height: int) -> None:
        if self._valid_pixel(u, v, width, height):
            self._system_store.set_main_pixel((u, v))
        else:
            self._system_store.set_main_pixel(None)

    def wheel(self, steps: float) -> None:
        if (
            self._accepting_input
            and self._main_focused
            and math.isfinite(steps)
            and steps != 0.0
        ):
            self._session.adjust_depth(self._active_camera_id, float(steps), self._z_step_m)

    def key_pressed(self, key: str) -> None:
        normalized = _normalize_key(key)
        if not self._accepting_input or not self._main_focused:
            return
        if normalized in self._gripper_bindings:
            if normalized not in self._pressed_gripper_keys:
                self._pressed_gripper_keys.add(normalized)
                self._gripper_bindings[normalized]()
            return
        if normalized in self._bindings:
            if not self._pressed_keys:
                result = self._session.begin_rotation()
                if not result.accepted:
                    return
            self._pressed_keys.add(normalized)

    def key_released(self, key: str) -> None:
        normalized = _normalize_key(key)
        if normalized in self._gripper_bindings:
            self._pressed_gripper_keys.discard(normalized)
            return
        self._pressed_keys.discard(normalized)

    def rotation_tick(self) -> None:
        if not self._accepting_input or not self._main_focused or not self._pressed_keys:
            return
        increments = {"roll": 0.0, "pitch": 0.0, "yaw": 0.0}
        for key in self._pressed_keys:
            axis, direction = self._bindings[key]
            increments[axis] += direction * self._rotation_step_rad
        if any(value != 0.0 for value in increments.values()):
            if self._rotation_view_quaternion is not None:
                # Match the phone: pitch up is -view X, yaw right is +view Y,
                # and roll turns around the latest target's TCP-local Z axis.
                self._session.rotate_hybrid(
                    self._rotation_view_quaternion,
                    (0.0, 0.0, 1.0),
                    -increments["pitch"], increments["yaw"], increments["roll"],
                )
            else:
                self._session.rotate_tool_frame(
                    increments["roll"], increments["pitch"], increments["yaw"]
                )

    def stop(self) -> None:
        self._accepting_input = False
        self._dragging = False
        self._filtered_mouse_xy = None
        self._main_focused = False
        self._pressed_keys.clear()
        self._pressed_gripper_keys.clear()

    @staticmethod
    def _valid_pixel(u: float, v: float, width: int, height: int) -> bool:
        return (
            width > 0
            and height > 0
            and math.isfinite(u)
            and math.isfinite(v)
            and 0.0 <= u < float(width)
            and 0.0 <= v < float(height)
        )


def _normalize_key(key: str) -> str:
    if key == " " or key.strip().upper() == "SPACE":
        return "SPACE"
    if key == "\t" or key.strip().upper() == "TAB":
        return "TAB"
    return key.strip().upper()
