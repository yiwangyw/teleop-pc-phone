from __future__ import annotations

import pytest

from ezgripper_ros2.hardware import EZGripperHardware, GripperNotCalibratedError
from ezgripper_ros2.settings import EZGripperSettings


class FakeGripper:
    def __init__(self, connection: Any, name: str, servo_ids: list[int]) -> None:
        self.connection = connection
        self.name = name
        self.servo_ids = servo_ids
        self.position = 0.0
        self.commands: list[tuple[float, float]] = []
        self.calibration_count = 0
        self.release_count = 0
        self.failure: Exception | None = None

    def calibrate(self) -> None:
        self.calibration_count += 1
        self.position = 0.0

    def goto_position(self, position: float, effort: float) -> None:
        if self.failure is not None:
            raise self.failure
        self.commands.append((position, effort))
        self.position = position

    def get_position(self) -> float:
        if self.failure is not None:
            raise self.failure
        return self.position

    def release(self) -> None:
        self.release_count += 1
        if self.failure is not None:
            raise self.failure


def make_hardware() -> tuple[EZGripperHardware, FakeGripper, list[dict[str, Any]]]:
    connections: list[dict[str, Any]] = []
    grippers: list[FakeGripper] = []

    def connection_factory(**kwargs: Any) -> dict[str, Any]:
        connections.append(kwargs)
        return kwargs

    def gripper_factory(connection: Any, name: str, servo_ids: list[int]) -> FakeGripper:
        gripper = FakeGripper(connection, name, servo_ids)
        grippers.append(gripper)
        return gripper

    hardware = EZGripperHardware(
        EZGripperSettings(
            port="/dev/ttyUSB0",
            servo_ids=(1,),
            default_effort_percent=50.0,
            open_position_percent=100.0,
            close_position_percent=0.0,
        ),
        connection_factory=connection_factory,
        gripper_factory=gripper_factory,
    )
    return hardware, grippers[0], connections


def test_hardware_uses_configured_connection_and_requires_calibration() -> None:
    hardware, gripper, connections = make_hardware()

    assert connections == [{"dev_name": "/dev/ttyUSB0", "baudrate": 57_600}]
    assert gripper.name == "ezgripper"
    assert gripper.servo_ids == [1]
    with pytest.raises(GripperNotCalibratedError):
        hardware.open()


def test_calibrated_open_and_close_use_configured_effort() -> None:
    hardware, gripper, _connections = make_hardware()

    hardware.calibrate()
    assert hardware.calibrated is True
    assert hardware.open() == pytest.approx(100.0)
    assert hardware.close() == pytest.approx(0.0)
    assert gripper.calibration_count == 1
    assert gripper.commands == [(100.0, 50.0), (0.0, 50.0)]


@pytest.mark.parametrize("operation", ["read", "move"])
def test_hardware_fault_invalidates_calibration(operation: str) -> None:
    hardware, gripper, _connections = make_hardware()
    hardware.calibrate()
    gripper.failure = RuntimeError("servo fault")

    with pytest.raises(RuntimeError, match="servo fault"):
        if operation == "read":
            hardware.position_percent()
        else:
            hardware.open()

    assert hardware.calibrated is False
    with pytest.raises(GripperNotCalibratedError):
        hardware.close()


def test_release_invalidates_calibration_and_calls_vendor_release() -> None:
    hardware, gripper, _connections = make_hardware()
    hardware.calibrate()

    hardware.release()

    assert gripper.release_count == 1
    assert hardware.calibrated is False
    with pytest.raises(GripperNotCalibratedError):
        hardware.open()
