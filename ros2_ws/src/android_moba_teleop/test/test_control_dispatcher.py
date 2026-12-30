from pathlib import Path
from types import SimpleNamespace
from threading import Event

import pytest

from android_moba_teleop.control_dispatcher import ControlDispatcher
from android_moba_teleop.protocol import ClientEvent, ProtocolError
from android_moba_teleop.settings import (
    AndroidTeleopSettings,
    ControlSettings,
    PhoneCameraSettings,
    ServerSettings,
)
from multiview_teleop.domain.command import CommandResult


class FakeSession:
    def __init__(self) -> None:
        self.events = []
        self.enabled = True
        self.reject_start = False
        self.reject_publish = False

    def begin_input_sequence(self):
        self.events.append(("sequence",))
        if self.reject_start or not self.enabled:
            return CommandResult.rejected("input_disabled", "")
        return CommandResult.accepted_result("started")

    def set_enabled(self, enabled):
        self.enabled = enabled
        self.events.append(("enabled", enabled))
        return CommandResult.accepted_result("enabled")

    def open_gripper(self):
        self.events.append(("open",))
        return CommandResult.accepted_result("open")

    def close_gripper(self):
        self.events.append(("close",))
        return CommandResult.accepted_result("close")

    def set_speed_scale(self, scale):
        self.events.append(("speed", scale))
        return CommandResult.accepted_result("speed")

    def publish_target_sample(self):
        self.events.append(("publish",))
        if self.reject_publish:
            return CommandResult.rejected("servo_unavailable", "")

    def begin_rotation(self):
        return self.begin_input_sequence()

    def rotate_hybrid(self, view, axis, pitch, yaw, roll):
        self.events.append(("hybrid", view, axis, pitch, yaw, roll))
        return CommandResult.accepted_result("target_updated")


class FakeInput:
    def __init__(self) -> None:
        self.events = []

    def wheel(self, steps):
        self.events.append(("wheel", steps))

    def end_drag(self):
        self.events.append(("end_drag",))

    def key_released(self, key):
        self.events.append(("released", key))

    def rotation_tick(self):
        self.events.append(("rotation_tick",))


def settings() -> AndroidTeleopSettings:
    return AndroidTeleopSettings(
        source_file=Path("settings.yaml"),
        multiview_application_file=Path("application.yaml"),
        server=ServerSettings(
            "127.0.0.1", 8765, Path("cert"), Path("key"), Path("token"), 0.5, 65536, 10
        ),
        camera=PhoneCameraSettings(
            "rear", 1920, 1080, "phone_optical", Path("intrinsics"), Path("handeye")
        ),
        control=ControlSettings(0.05),
    )


def dispatcher() -> tuple[ControlDispatcher, FakeSession, FakeInput]:
    session = FakeSession()
    input_controller = FakeInput()
    composition = SimpleNamespace(
        session=session,
        input_controller=input_controller,
        view_quaternion=(0.0, 0.0, 0.0, 1.0),
        motion_fault=Event(),
        system_store=SimpleNamespace(update_command_result=lambda result: None),
        config=SimpleNamespace(
            control=SimpleNamespace(z_step_m=0.005),
            keys=SimpleNamespace(
                roll_negative="A", roll_positive="D", pitch_positive="W",
                pitch_negative="S", yaw_negative="Q", yaw_positive="E",
            ),
        ),
    )
    return ControlDispatcher(composition, settings()), session, input_controller


def test_depth_gesture_starts_one_sequence_and_integrates_at_velocity() -> None:
    value, session, input_controller = dispatcher()
    value.dispatch(ClientEvent(1, "depth", {"value": 0.5}))
    start = value._last_depth_tick
    value.depth_tick(start + 0.02)
    value.depth_tick(start + 0.04)
    value.dispatch(ClientEvent(2, "depth", {"value": 0.0}))
    assert session.events == [("sequence",)]
    assert [event[1] for event in input_controller.events] == pytest.approx([0.1, 0.1])


def test_stale_event_and_wrong_touch_dimensions_are_rejected() -> None:
    value, _session, _input_controller = dispatcher()
    value.dispatch(ClientEvent(1, "heartbeat", {}))
    with pytest.raises(ProtocolError, match="increase monotonically"):
        value.dispatch(ClientEvent(1, "heartbeat", {}))
    with pytest.raises(ProtocolError, match="1920x1080"):
        value.dispatch(
            ClientEvent(
                2,
                "drag_begin",
                {"u": 1.0, "v": 1.0, "width": 1280, "height": 720},
            )
        )


def test_disarm_releases_input_and_disables_session() -> None:
    value, session, input_controller = dispatcher()
    value.depth_value = 1.0
    value.disarm()
    assert value.depth_value == 0.0
    assert ("end_drag",) in input_controller.events
    assert session.events[-1] == ("enabled", False)


def deterministic_dispatcher():
    value, session, inputs = dispatcher()
    now = [10.0]
    value._clock = lambda: now[0]
    value.last_activity = now[0]
    value.clear_input()
    return value, session, inputs, now


def send(value, kind, **payload):
    return value.dispatch(ClientEvent(value.last_event_id + 1, kind, payload))


def rotations(session):
    return [event[-3:] for event in session.events if event[0] == "hybrid"]


def test_outer_hold_uses_monotonic_elapsed_and_fixed_signs():
    value, session, _, now = deterministic_dispatcher()
    send(value, "orientation_button_down", action="pitch_up")
    send(value, "orientation_button_down", action="yaw_right")
    now[0] += 0.02
    value.rotation_tick()
    now[0] += 0.03
    value.rotation_tick()
    speed = value.settings.control.pitch_speed_rad_s
    assert rotations(session)[0] == pytest.approx((-speed * 0.02, speed * 0.02, 0))
    assert rotations(session)[1] == pytest.approx((-speed * 0.03, speed * 0.03, 0))
    send(value, "orientation_button_up", action="pitch_up")
    send(value, "orientation_button_up", action="yaw_right")
    now[0] += 0.04
    value.rotation_tick()
    assert len(rotations(session)) == 2
    assert session.events.count(("sequence",)) == 1


def test_opposing_buttons_cancel_and_duplicate_down_does_not_restart_clock():
    value, session, _, now = deterministic_dispatcher()
    for action in ("pitch_up", "pitch_down", "yaw_left", "yaw_right"):
        send(value, "orientation_button_down", action=action)
    now[0] += 0.02
    value.rotation_tick()
    assert rotations(session) == []
    send(value, "orientation_button_up", action="pitch_down")
    baseline = value._last_rotation_tick
    now[0] += 0.01
    send(value, "orientation_button_down", action="pitch_up")
    assert value._last_rotation_tick == baseline


def test_roll_displacement_drains_once_without_dt_scaling_and_release_keeps_final_sample():
    value, session, _, now = deterministic_dispatcher()
    send(value, "roll_begin")
    now[0] += 0.04
    value.rotation_tick()
    assert rotations(session) == []
    for interval in (0.02, 0.06):
        send(value, "roll_delta", delta_angle_rad=0.005)
        now[0] += interval
        value.rotation_tick()
    send(value, "roll_delta", delta_angle_rad=0.003)
    send(value, "roll_end")
    send(value, "roll_delta", delta_angle_rad=0.9)
    now[0] += 0.04
    value.rotation_tick()
    now[0] += 0.04
    value.rotation_tick()
    assert [r[2] for r in rotations(session)] == pytest.approx([0.005, 0.005, 0.003])


def test_saturation_drops_excess_and_limits_combined_angular_velocity():
    value, session, _, now = deterministic_dispatcher()
    send(value, "roll_begin")
    send(value, "orientation_button_down", action="pitch_up")
    for _ in range(200):
        send(value, "roll_delta", delta_angle_rad=1.0)
    now[0] += 0.01
    value.rotation_tick()
    result = rotations(session)[0]
    assert sum(abs(v) for v in result) <= 0.010000001
    send(value, "orientation_button_up", action="pitch_up")
    now[0] += 0.04
    value.rotation_tick()
    assert len(rotations(session)) == 1


def test_touch_cancellation_discards_pending_roll():
    value, session, _, now = deterministic_dispatcher()
    send(value, "roll_begin")
    send(value, "roll_delta", delta_angle_rad=0.01)
    send(value, "roll_end", cancelled=True)
    now[0] += 0.04
    value.rotation_tick()
    assert rotations(session) == []


def test_new_roll_touch_does_not_erase_previous_gestures_final_displacement():
    value, session, _, now = deterministic_dispatcher()
    send(value, "roll_begin")
    send(value, "roll_delta", delta_angle_rad=0.003)
    send(value, "roll_end")
    send(value, "roll_begin")
    now[0] += 0.04
    value.rotation_tick()
    assert rotations(session) == [(0.0, 0.0, 0.003)]


def test_scheduling_pause_resets_baseline_and_drops_old_displacement():
    value, session, _, now = deterministic_dispatcher()
    send(value, "orientation_button_down", action="yaw_left")
    send(value, "roll_begin")
    send(value, "roll_delta", delta_angle_rad=0.02)
    now[0] += 0.2
    value.rotation_tick()
    assert rotations(session) == []
    now[0] += 0.04
    value.rotation_tick()
    assert rotations(session)[0] == pytest.approx((0, -0.436332313 * 0.04, 0))


@pytest.mark.parametrize("cause", ["hold", "timeout", "disconnect", "fault", "publish"])
def test_stopping_clears_inputs_and_does_not_replay_on_enable(cause):
    value, session, _, now = deterministic_dispatcher()
    send(value, "roll_begin")
    send(value, "roll_delta", delta_angle_rad=0.01)
    send(value, "orientation_button_down", action="pitch_up")
    if cause == "hold":
        send(value, "hold")
    elif cause == "timeout":
        now[0] += 0.6
        send(value, "heartbeat")
        assert not session.enabled
    elif cause == "disconnect":
        session.enabled = False
        value.rotation_tick()
    elif cause == "fault":
        value.composition.motion_fault.set()
        value.rotation_tick()
    else:
        session.reject_publish = True
        assert not value.publish_tick().accepted
    assert not value._pressed_buttons and not value._roll_active and value._pending_roll == 0
    send(value, "enable", enabled=True)
    now[0] += 0.04
    value.rotation_tick()
    assert rotations(session) == []


def test_rejected_start_never_latches_a_button_or_roll():
    value, session, _, now = deterministic_dispatcher()
    session.reject_start = True
    assert not send(value, "orientation_button_down", action="yaw_left").accepted
    assert not send(value, "roll_begin").accepted
    now[0] += 0.04
    value.rotation_tick()
    assert rotations(session) == []
