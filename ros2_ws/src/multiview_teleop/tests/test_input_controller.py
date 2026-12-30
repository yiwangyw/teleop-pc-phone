from __future__ import annotations

from dataclasses import dataclass, field

import pytest

from multiview_teleop.application.input_controller import InputController, InputKeyBindings
from multiview_teleop.application.system_state_store import SystemStateStore
from multiview_teleop.domain.command import CommandResult


@dataclass
class RecordingSession:
    events: list[tuple] = field(default_factory=list)

    def begin_xy_drag(self, camera_id: str, u: float, v: float) -> CommandResult:
        self.events.append(("begin", camera_id, u, v))
        return CommandResult.accepted_result("started")

    def update_xy(self, camera_id: str, u: float, v: float) -> CommandResult:
        self.events.append(("xy", camera_id, u, v))
        return CommandResult.accepted_result("queued")

    def end_xy_drag(self) -> None:
        self.events.append(("end",))

    def adjust_depth(
        self, camera_id: str, steps: float, increment: float
    ) -> CommandResult:
        self.events.append(("depth", camera_id, steps, increment))
        return CommandResult.accepted_result("queued")

    def begin_rotation(self) -> CommandResult:
        self.events.append(("rotation_begin",))
        return CommandResult.accepted_result("started")

    def rotate_tool_frame(self, roll: float, pitch: float, yaw: float) -> CommandResult:
        self.events.append(("rotation", roll, pitch, yaw))
        return CommandResult.accepted_result("queued")

    def close_gripper(self) -> CommandResult:
        self.events.append(("gripper_close",))
        return CommandResult.accepted_result("gripper_close_requested")

    def open_gripper(self) -> CommandResult:
        self.events.append(("gripper_open",))
        return CommandResult.accepted_result("gripper_open_requested")


def controller(
    session: RecordingSession,
    *,
    mouse_xy_deadband_px: float = 0.0,
    mouse_xy_filter_alpha: float = 1.0,
) -> InputController:
    return InputController(
        session,  # type: ignore[arg-type]
        SystemStateStore(),
        InputKeyBindings("A", "D", "W", "S", "Q", "E"),
        z_step_m=0.005,
        mouse_xy_deadband_px=mouse_xy_deadband_px,
        mouse_xy_filter_alpha=mouse_xy_filter_alpha,
        rotation_step_deg=2.0,
        rotation_speed_scale=0.5,
    )


def test_drag_accepts_only_original_image_pixels() -> None:
    session = RecordingSession()
    value = controller(session)

    value.begin_drag(100.0, 50.0, 1920, 1080)
    value.drag_to(101.0, 51.0, 1920, 1080)
    value.drag_to(1920.0, 51.0, 1920, 1080)
    value.end_drag()

    assert session.events == [
        ("begin", "front", 100.0, 50.0),
        ("xy", "front", 101.0, 51.0),
        ("end",),
    ]


def test_mouse_xy_deadband_and_ema_filter_are_reset_for_each_drag() -> None:
    session = RecordingSession()
    value = controller(
        session,
        mouse_xy_deadband_px=2.0,
        mouse_xy_filter_alpha=0.35,
    )

    value.begin_drag(100.0, 50.0, 1920, 1080)
    assert value.drag_to(101.0, 51.0, 1920, 1080) is None
    result = value.drag_to(110.0, 50.0, 1920, 1080)
    value.end_drag()
    value.begin_drag(300.0, 200.0, 1920, 1080)
    value.drag_to(310.0, 200.0, 1920, 1080)

    assert result is not None and result.accepted
    assert session.events == [
        ("begin", "front", 100.0, 50.0),
        ("xy", "front", pytest.approx(103.5), pytest.approx(50.0)),
        ("end",),
        ("begin", "front", 300.0, 200.0),
        ("xy", "front", pytest.approx(303.5), pytest.approx(200.0)),
    ]


def test_wheel_and_held_keys_require_front_focus() -> None:
    session = RecordingSession()
    value = controller(session)
    value.wheel(1.0)
    value.key_pressed("D")
    value.rotation_tick()
    assert session.events == []

    value.set_front_focus(True)
    value.wheel(-2.0)
    value.key_pressed("D")
    value.key_pressed("W")
    value.rotation_tick()

    assert session.events[0] == ("depth", "front", -2.0, 0.005)
    assert session.events[1] == ("rotation_begin",)
    _, roll, pitch, yaw = session.events[2]
    assert roll == pytest.approx(0.017453293)
    assert pitch == pytest.approx(0.017453293)
    assert yaw == 0.0


def test_each_rotation_gesture_starts_one_fresh_ik_sequence() -> None:
    session = RecordingSession()
    value = controller(session)
    value.set_front_focus(True)

    value.key_pressed("D")
    value.key_pressed("W")
    value.rotation_tick()
    value.key_released("D")
    value.rotation_tick()
    value.key_released("W")

    value.key_pressed("Q")
    value.rotation_tick()

    assert [event for event in session.events if event[0] == "rotation_begin"] == [
        ("rotation_begin",),
        ("rotation_begin",),
    ]


def test_space_closes_and_tab_opens_once_per_press_with_front_focus() -> None:
    session = RecordingSession()
    value = controller(session)

    value.key_pressed(" ")
    value.set_front_focus(True)
    value.key_pressed(" ")
    value.key_pressed("SPACE")
    value.key_released(" ")
    value.key_pressed("SPACE")
    value.key_pressed("\t")
    value.key_pressed("TAB")
    value.key_released("TAB")
    value.key_pressed("TAB")

    assert session.events == [
        ("gripper_close",),
        ("gripper_close",),
        ("gripper_open",),
        ("gripper_open",),
    ]


def test_gripper_bindings_must_be_unique() -> None:
    with pytest.raises(ValueError, match="must be unique"):
        InputKeyBindings("A", "D", "W", "S", "Q", "E", "SPACE", "SPACE")
