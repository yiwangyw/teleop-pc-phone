from __future__ import annotations

import math
from dataclasses import dataclass


@dataclass(frozen=True, slots=True)
class EZGripperSettings:
    """Validated hardware settings and ROS/native unit conversions."""

    port: str = "/dev/ttyUSB0"
    baudrate: int = 57_600
    servo_ids: tuple[int, ...] = (1,)
    gripper_name: str = "ezgripper"
    default_effort_percent: float = 50.0
    motion_speed_percent_per_s: float = 25.0
    open_position_percent: float = 100.0
    close_position_percent: float = 0.0
    max_width_m: float = 0.145
    rated_force_newtons: float = 35.0
    position_tolerance_percent: float = 2.0

    def __post_init__(self) -> None:
        if not self.port.strip():
            raise ValueError("port must not be empty")
        if not 1 <= self.baudrate:
            raise ValueError("baudrate must be positive")
        if not self.servo_ids:
            raise ValueError("servo_ids must contain at least one servo ID")
        if len(set(self.servo_ids)) != len(self.servo_ids):
            raise ValueError("servo_ids must be unique")
        if any(servo_id < 0 or servo_id > 253 for servo_id in self.servo_ids):
            raise ValueError("servo IDs must be between 0 and 253")
        if not self.gripper_name.strip():
            raise ValueError("gripper_name must not be empty")
        for name, value in (
            ("default_effort_percent", self.default_effort_percent),
            ("open_position_percent", self.open_position_percent),
            ("close_position_percent", self.close_position_percent),
            ("position_tolerance_percent", self.position_tolerance_percent),
        ):
            if not math.isfinite(value) or value < 0.0 or value > 100.0:
                raise ValueError(f"{name} must be within [0, 100]")
        if self.open_position_percent == self.close_position_percent:
            raise ValueError("open and close positions must differ")
        if (
            not math.isfinite(self.motion_speed_percent_per_s)
            or not 1.0 <= self.motion_speed_percent_per_s <= 100.0
        ):
            raise ValueError("motion_speed_percent_per_s must be within [1, 100]")
        if not math.isfinite(self.max_width_m) or self.max_width_m <= 0.0:
            raise ValueError("max_width_m must be positive")
        if (
            not math.isfinite(self.rated_force_newtons)
            or self.rated_force_newtons <= 0.0
        ):
            raise ValueError("rated_force_newtons must be positive")

    def validate_native_command(
        self, position_percent: float, effort_percent: float
    ) -> None:
        lower = min(self.open_position_percent, self.close_position_percent)
        upper = max(self.open_position_percent, self.close_position_percent)
        if not math.isfinite(position_percent) or not lower <= position_percent <= upper:
            raise ValueError(
                f"position must be within the configured native range [{lower}, {upper}]"
            )
        if not math.isfinite(effort_percent) or not 0.0 <= effort_percent <= 100.0:
            raise ValueError("effort must be within [0, 100]")

    def native_position_from_gap(self, gap_m: float) -> float:
        """Map the standard ROS gripper gap in metres to EZGripper percent."""

        if not math.isfinite(gap_m) or not 0.0 <= gap_m <= self.max_width_m:
            raise ValueError(f"gripper gap must be within [0, {self.max_width_m}] metres")
        fraction_open = gap_m / self.max_width_m
        return self.close_position_percent + fraction_open * (
            self.open_position_percent - self.close_position_percent
        )

    def gap_from_native_position(self, position_percent: float) -> float:
        self.validate_native_command(position_percent, self.default_effort_percent)
        fraction_open = (
            (position_percent - self.close_position_percent)
            / (self.open_position_percent - self.close_position_percent)
        )
        return fraction_open * self.max_width_m

    def effort_percent_from_newtons(self, effort_newtons: float) -> float:
        """Use the configured default when a standard action requests no limit."""

        if not math.isfinite(effort_newtons) or effort_newtons < 0.0:
            raise ValueError("effort must be finite and nonnegative")
        if effort_newtons == 0.0:
            return self.default_effort_percent
        if effort_newtons > self.rated_force_newtons:
            raise ValueError(
                f"effort must not exceed the rated {self.rated_force_newtons} N"
            )
        return effort_newtons * 100.0 / self.rated_force_newtons

    def newtons_from_effort_percent(self, effort_percent: float) -> float:
        self.validate_native_command(self.close_position_percent, effort_percent)
        return effort_percent * self.rated_force_newtons / 100.0
