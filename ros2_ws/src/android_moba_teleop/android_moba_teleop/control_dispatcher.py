from __future__ import annotations

import time
from typing import Any, Callable

from multiview_teleop.domain.command import CommandResult

from .protocol import ClientEvent, ProtocolError
from .settings import AndroidTeleopSettings


class ControlDispatcher:
    """Phone intents share the existing target store, sampler, and robot backend."""

    def __init__(
        self, composition: Any, settings: AndroidTeleopSettings,
        clock: Callable[[], float] = time.monotonic,
    ) -> None:
        self.composition = composition
        self.settings = settings
        self.last_event_id = -1
        self._clock = clock
        self.last_activity = clock()
        self.depth_value = 0.0
        self._last_depth_tick = self.last_activity
        self._last_rotation_tick = self.last_activity
        self._pressed_buttons: set[str] = set()
        self._roll_active = False
        self._pending_roll = 0.0

    def dispatch(self, event: ClientEvent) -> CommandResult | None:
        if event.event_id <= self.last_event_id:
            raise ProtocolError("stale_event", "event_id must increase monotonically")
        self.last_event_id = event.event_id
        now = self._clock()
        # Expire stale held input before a heartbeat can refresh the motion lease.
        self._check_input_health(now)
        self.last_activity = now
        event_type = event.event_type
        payload = event.payload
        session = self.composition.session
        input_controller = self.composition.input_controller

        if event_type == "heartbeat":
            return None
        if event_type == "enable":
            self.clear_input()
            self.composition.motion_fault.clear()
            return session.set_enabled(payload["enabled"])
        if event_type in {"drag_begin", "drag_move"}:
            self._check_dimensions(payload["width"], payload["height"])
            if event_type == "drag_begin":
                input_controller.begin_drag(
                    payload["u"], payload["v"], payload["width"], payload["height"]
                )
                return self._latest_result()
            return input_controller.drag_to(
                payload["u"], payload["v"], payload["width"], payload["height"]
            )
        if event_type == "drag_end":
            input_controller.end_drag()
            return None
        if event_type == "depth":
            value = payload["value"]
            if self.depth_value == 0.0 and value != 0.0:
                result = session.begin_input_sequence()
                if not result.accepted:
                    self.depth_value = 0.0
                    return result
                self._last_depth_tick = now
            self.depth_value = value
            return None
        if event_type == "orientation_button_down":
            action = payload["action"]
            if action not in self._pressed_buttons:
                if not self._pressed_buttons and not self._roll_active:
                    result = session.begin_rotation()
                    if not result.accepted:
                        return result
                self._last_rotation_tick = now
                self._pressed_buttons.add(action)
            return None
        if event_type == "orientation_button_up":
            self._pressed_buttons.discard(payload["action"])
            return None
        if event_type == "roll_begin":
            if not self._roll_active:
                if not self._pressed_buttons:
                    result = session.begin_rotation()
                    if not result.accepted:
                        return result
                    self._last_rotation_tick = now
                self._roll_active = True
            return None
        if event_type == "roll_delta":
            if self._roll_active and session.enabled:
                control = self.settings.control
                # This is displacement; never multiply it by elapsed time.
                delta = (
                    control.roll_sign * control.roll_sensitivity * payload["delta_angle_rad"]
                )
                self._pending_roll = _clamp(self._pending_roll + delta, control.max_increment_rad)
            return None
        if event_type == "roll_end":
            # Final displacement already generated before release is consumed on
            # the next tick once. Further deltas are ignored until a new begin.
            self._roll_active = False
            if payload.get("cancelled", False):
                self._pending_roll = 0.0
            return None
        if event_type == "gripper_open":
            return session.open_gripper()
        if event_type == "gripper_close":
            return session.close_gripper()
        if event_type == "speed_scale":
            return session.set_speed_scale(payload["scale"])
        if event_type == "hold":
            return self.disarm()
        raise AssertionError(f"validated but unhandled event: {event_type}")

    def depth_tick(self, now: float | None = None) -> None:
        current = self._clock() if now is None else now
        if not self._check_input_health(current):
            return
        elapsed = current - self._last_depth_tick
        self._last_depth_tick = current
        if self.depth_value == 0.0 or not 0.0 < elapsed <= self.settings.control.pause_reset_s:
            return
        step_m = self.composition.config.control.z_step_m
        wheel_steps = self.depth_value * self.settings.control.depth_speed_m_s * elapsed / step_m
        self.composition.input_controller.wheel(wheel_steps)

    def rotation_tick(self, now: float | None = None) -> CommandResult | None:
        current = self._clock() if now is None else now
        if not self._check_input_health(current):
            return None
        elapsed = current - self._last_rotation_tick
        self._last_rotation_tick = current
        roll, self._pending_roll = self._pending_roll, 0.0
        control = self.settings.control
        if not 0.0 < elapsed <= control.pause_reset_s:
            return None
        pitch_input = int("pitch_up" in self._pressed_buttons) - int("pitch_down" in self._pressed_buttons)
        yaw_input = int("yaw_right" in self._pressed_buttons) - int("yaw_left" in self._pressed_buttons)
        pitch = control.pitch_sign * pitch_input * control.pitch_speed_rad_s * elapsed
        yaw = control.yaw_sign * yaw_input * control.yaw_speed_rad_s * elapsed
        # Sum of axis-angle magnitudes bounds the combined quaternion's rotation.
        # Time only limits displacement; it never scales the raw roll mapping.
        length = abs(pitch) + abs(yaw) + abs(roll)
        limit = min(control.max_increment_rad, control.max_angular_speed_rad_s * elapsed)
        scale = min(1.0, limit / length) if length else 1.0
        pitch, yaw, roll = pitch * scale, yaw * scale, roll * scale
        if pitch == yaw == roll == 0.0:
            return None
        result = self.composition.session.rotate_hybrid(
            self.composition.view_quaternion, control.roll_axis, pitch, yaw, roll
        )
        if not result.accepted:
            self.clear_input()
        return result

    def publish_tick(self) -> CommandResult | None:
        if not self._check_input_health(self._clock()):
            return None
        result = self.composition.session.publish_target_sample()
        if result is not None and not result.accepted:
            # Shared publisher retries a dirty target; Android disarms so rejected
            # touch intent cannot resume after the backend recovers.
            self.disarm()
            self.composition.system_store.update_command_result(result)
        return result

    def clear_input(self) -> None:
        self.depth_value = 0.0
        self._pressed_buttons.clear()
        self._roll_active = False
        self._pending_roll = 0.0
        self._last_depth_tick = self._last_rotation_tick = self._clock()
        self.composition.input_controller.end_drag()

    def disarm(self) -> CommandResult:
        self.clear_input()
        return self.composition.session.set_enabled(False)

    def _check_input_health(self, now: float) -> bool:
        session = self.composition.session
        if not session.enabled:
            self.clear_input()
            return False
        if (
            now - self.last_activity > self.settings.control.input_timeout_s
            or self.composition.motion_fault.is_set()
        ):
            self.disarm()
            return False
        return True

    def _check_dimensions(self, width: int, height: int) -> None:
        camera = self.settings.camera
        if (width, height) != (camera.width, camera.height):
            raise ProtocolError(
                "camera_mismatch",
                f"touch coordinates must use calibrated {camera.width}x{camera.height}",
            )

    def _latest_result(self) -> CommandResult | None:
        return self.composition.system_store.snapshot().command_result


def _clamp(value: float, limit: float) -> float:
    return min(limit, max(-limit, value))
