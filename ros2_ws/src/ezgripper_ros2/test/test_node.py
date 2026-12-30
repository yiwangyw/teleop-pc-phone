from __future__ import annotations

from pathlib import Path
from types import SimpleNamespace
from typing import Any

import pytest
import rclpy
from control_msgs.action import GripperCommand
from rclpy.action import GoalResponse
from std_srvs.srv import Trigger

from ezgripper_ros2.node import EZGripperNode, describe_hardware_error
from ezgripper_ros2.settings import EZGripperSettings


class FakeHardware:
    def __init__(self, settings: EZGripperSettings) -> None:
        self.settings = settings
        self.calibrated = False
        self.position = settings.close_position_percent

    def calibrate(self) -> None:
        self.calibrated = True

    def open(self) -> float:
        self.position = self.settings.open_position_percent
        return self.position

    def close(self) -> float:
        self.position = self.settings.close_position_percent
        return self.position

    def release(self) -> None:
        self.calibrated = False

    def move(self, position: float, _effort: float) -> float:
        self.position = position
        return position

    def position_percent(self) -> float:
        return self.position


@pytest.mark.parametrize(
    ("motion", "actual", "success", "message"),
    [
        ("open", 100.0, True, "open complete"),
        ("open", 99.0, True, "open complete"),
        ("open", 29.0, False, "open failed"),
        ("close", 0.0, True, "close complete"),
        ("close", 29.0, True, "possible object contact"),
    ],
)
def test_motion_service_reports_measured_outcome(motion, actual, success, message):
    messages = []
    logger = SimpleNamespace(info=messages.append, error=messages.append)
    node = SimpleNamespace(_settings=EZGripperSettings(), get_logger=lambda: logger)
    response = EZGripperNode._run_service_motion(
        node, motion, lambda: actual, Trigger.Response()
    )
    assert response.success is success
    assert message in response.message
    assert f"{actual:.1f}%" in response.message
    assert messages == [response.message]


@pytest.mark.parametrize(
    ("code", "expected"),
    [
        (4, "over-temperature"),
        (32, "overload"),
        (36, "over-temperature, overload"),
    ],
)
def test_numeric_dynamixel_errors_are_described(code: int, expected: str) -> None:
    detail = describe_hardware_error(RuntimeError(f"Dynamixel error: {code}"))
    assert expected in detail
    if code & 4:
        assert "cool for at least 20 minutes" in detail


def test_node_defaults_match_the_real_hardware_configuration(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    captured: dict[str, Any] = {}

    def hardware_factory(settings: EZGripperSettings) -> FakeHardware:
        hardware = FakeHardware(settings)
        captured["hardware"] = hardware
        return hardware

    monkeypatch.setenv("ROS_LOG_DIR", str(tmp_path))
    rclpy.init(args=[])
    node = EZGripperNode(hardware_factory=hardware_factory)
    try:
        hardware = captured["hardware"]
        assert hardware.settings.port == "/dev/ttyUSB0"
        assert hardware.settings.servo_ids == (1,)
        assert hardware.settings.default_effort_percent == 50.0
        assert hardware.settings.open_position_percent == 100.0
        assert hardware.settings.close_position_percent == 0.0
        services = {name for name, _types in node.get_service_names_and_types()}
        assert "/ezgripper/calibrate" in services
        assert "/ezgripper/open" in services
        assert "/ezgripper/close" in services
        assert "/ezgripper/release" in services

        goal = GripperCommand.Goal()
        goal.command.position = 0.145
        goal.command.max_effort = 0.0
        assert node._goal_callback(goal) == GoalResponse.REJECT
        hardware.calibrate()
        assert node._goal_callback(goal) == GoalResponse.ACCEPT
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
