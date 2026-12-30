from __future__ import annotations

import math

import pytest

pytest.importorskip("libezgripper")
from libezgripper import ezgripper_base

from ezgripper_ros2 import speed_control
from ezgripper_ros2.hardware import EZGripperHardware
from ezgripper_ros2.settings import EZGripperSettings


class FakeClock:
    now = 0.0

    def monotonic(self) -> float:
        return self.now

    def sleep(self, duration: float) -> None:
        self.now += duration


class FakeServo:
    def __init__(self, clock: FakeClock, servo_id: int) -> None:
        self.clock = clock
        self.servo_id = servo_id
        self.position = 1000.0
        self.target = self.position
        self.speed = 0
        self.torque_enabled = False
        self.torque_mode = False
        self.last_read = clock.now
        self.blocked = False
        self.never_stops = False
        self.failure: Exception | None = None
        self.writes: list[tuple[int, list[int]]] = []

    def ensure_byte_set(self, address: int, value: int) -> None:
        self.write_address(address, [value])

    def write_word(self, address: int, value: int) -> None:
        self.write_address(address, [value & 0xFF, (value >> 8) & 0xFF])

    def write_address(self, address: int, data: list[int]) -> None:
        if self.failure:
            raise self.failure
        self.writes.append((address, data))
        if address == 24:
            self.torque_enabled = bool(data[0])
        elif address == 70:
            self.torque_mode = bool(data[0])
            # MX-64 firmware replaces Goal Position with Present Position
            # when position control is selected, even if it was already selected.
            if not self.torque_mode:
                self.target = self.position
                self.torque_enabled = False
        elif address == 30:
            self.target = data[0] + 256 * data[1]
            if self.target >= 32768:
                self.target -= 65536
            if len(data) >= 4:
                self.speed = data[2] + 256 * data[3]

    def read_encoder(self) -> int:
        if self.failure:
            raise self.failure
        dt = self.clock.now - self.last_read
        self.last_read = self.clock.now
        step = self.speed * 0.114 * 4096 / 60.0 * dt
        if not self.torque_enabled or self.torque_mode:
            return round(self.position) & 0xFFFF
        if self.never_stops:
            self.position += step
        elif not self.blocked:
            self.position += max(-step, min(step, self.target - self.position))
        return round(self.position) & 0xFFFF

    def read_word_signed(self, address: int) -> int:
        assert address == 36
        value = self.read_encoder()
        return value - 65536 if value >= 32768 else value


@pytest.fixture
def clock(monkeypatch: pytest.MonkeyPatch) -> FakeClock:
    clock = FakeClock()
    monkeypatch.setattr(speed_control, "time", clock)
    monkeypatch.setattr(ezgripper_base, "Robotis_Servo", FakeServo)
    return clock


def make_gripper(clock: FakeClock, speed: float = 25.0, ids=(1,)):
    gripper = speed_control.SpeedLimitedGripper(
        clock, "test", list(ids), speed_percent_per_s=speed
    )
    gripper.zero_positions = [1000] * len(ids)
    return gripper


@pytest.mark.parametrize("speed", [25.0, 10.0, 1.0])
def test_full_open_and_close_obey_speed_and_retain_effort(clock, speed):
    gripper = make_gripper(clock, speed)
    for target in (100.0, 0.0):
        started = clock.now
        gripper.goto_position(target, 50.0)
        assert clock.now - started >= 100.0 / speed
        assert gripper.get_position() == target
        servo = gripper.servos[0]
        assert 1 <= servo.speed <= 1023
        assert (70, [1]) not in servo.writes
        # 50% travel effort and the vendor's 13% holding effort.
        assert (34, [144, 1]) in servo.writes  # 400 / 800
        assert servo.writes[-2] == (34, [104, 0])
    assert gripper.servos[0].target == 1000


def test_close_against_object_stays_in_speed_limited_position_mode(clock):
    gripper = make_gripper(clock)
    servo = gripper.servos[0]
    servo.position = 2250.0
    servo.blocked = True
    gripper.goto_position(0.0, 50.0)
    assert gripper.get_position() == 50.0
    assert servo.target == 1000
    assert (70, [1]) not in servo.writes
    assert servo.writes[-2] == (34, [104, 0])


def test_waits_for_all_servos_even_if_first_contacts_object(clock):
    gripper = make_gripper(clock, ids=(1, 2))
    gripper.servos[0].blocked = True
    gripper.goto_position(100.0, 50.0)
    assert clock.now >= 4.0
    assert gripper.get_position(1) == 100.0


def test_timeout_reduces_effort_and_reports_failure(clock):
    gripper = make_gripper(clock)
    gripper.servos[0].never_stops = True
    with pytest.raises(TimeoutError, match="did not stop"):
        gripper.goto_position(100.0, 5.0)
    assert gripper.servos[0].writes[-2] == (34, [40, 0])


def test_negative_calibration_zero_is_encoded_as_signed_word(clock):
    gripper = make_gripper(clock)
    gripper.zero_positions = [-1000]
    gripper.servos[0].position = -1000.0
    gripper.goto_position(0.0, 50.0)
    assert gripper.servos[0].target == -1000
    assert gripper.get_position() == 0.0


def test_first_open_after_torque_calibration_and_repeated_close(clock):
    gripper = make_gripper(clock)
    servo = gripper.servos[0]
    servo.torque_mode = True
    servo.torque_enabled = True
    servo.target = -2000.0  # stale goal from before calibration
    for target in (100.0, 0.0, 0.0, 100.0):
        gripper.goto_position(target, 50.0)
        assert gripper.get_position() == target
        assert servo.torque_enabled
        assert not servo.torque_mode


def test_release_removes_position_holding_torque(clock):
    gripper = make_gripper(clock)
    servo = gripper.servos[0]
    gripper.goto_position(100.0, 50.0)
    gripper.release()
    assert not servo.torque_enabled
    assert not servo.torque_mode
    # A released motor must not hold the commanded position against displacement.
    servo.position -= 500
    clock.sleep(1.0)
    assert gripper.get_position() == 80.0


@pytest.mark.parametrize("speed", [0.0, 0.5, 101.0, math.nan, math.inf])
def test_bad_speed_is_rejected_before_connecting(clock, speed):
    with pytest.raises(ValueError, match="speed_percent_per_s"):
        make_gripper(clock, speed)


def test_hardware_default_factory_applies_configured_speed(clock):
    hardware = EZGripperHardware(
        EZGripperSettings(motion_speed_percent_per_s=10.0),
        connection_factory=lambda **kwargs: clock,
    )
    assert isinstance(hardware._gripper, speed_control.SpeedLimitedGripper)
    assert hardware._gripper._speed == 32
    assert hardware.calibrated is False
