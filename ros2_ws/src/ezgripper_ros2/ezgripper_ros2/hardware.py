from __future__ import annotations

import threading
from collections.abc import Callable
from functools import partial
from typing import Any

from .settings import EZGripperSettings


class GripperNotCalibratedError(RuntimeError):
    """Raised when a motion or position read is attempted before calibration."""


class EZGripperHardware:
    """Thread-safe adapter around SAKE Robotics' ``libezgripper`` driver."""

    def __init__(
        self,
        settings: EZGripperSettings,
        *,
        connection_factory: Callable[..., Any] | None = None,
        gripper_factory: Callable[..., Any] | None = None,
    ) -> None:
        if connection_factory is None or gripper_factory is None:
            from libezgripper import create_connection

            from .speed_control import SpeedLimitedGripper

            connection_factory = connection_factory or create_connection
            gripper_factory = gripper_factory or partial(
                SpeedLimitedGripper,
                speed_percent_per_s=settings.motion_speed_percent_per_s,
            )
        self.settings = settings
        self._lock = threading.RLock()
        self._calibrated = False
        self._connection = connection_factory(
            dev_name=settings.port,
            baudrate=settings.baudrate,
        )
        self._gripper = gripper_factory(
            self._connection,
            settings.gripper_name,
            list(settings.servo_ids),
        )

    @property
    def calibrated(self) -> bool:
        with self._lock:
            return self._calibrated

    def calibrate(self) -> None:
        """Calibrate the zero point; the vendor routine physically closes the gripper."""

        with self._lock:
            self._calibrated = False
            self._gripper.calibrate()
            self._calibrated = True

    def move(self, position_percent: float, effort_percent: float) -> float:
        self.settings.validate_native_command(position_percent, effort_percent)
        with self._lock:
            self._require_calibrated()
            try:
                self._gripper.goto_position(position_percent, effort_percent)
                return float(self._gripper.get_position())
            except Exception:
                # The vendor calibration stores a process-local encoder zero.
                # Do not keep commanding after a servo/serial fault or a power
                # cycle; require the operator to inspect and recalibrate first.
                self._calibrated = False
                raise

    def open(self) -> float:
        return self.move(
            self.settings.open_position_percent,
            self.settings.default_effort_percent,
        )

    def close(self) -> float:
        return self.move(
            self.settings.close_position_percent,
            self.settings.default_effort_percent,
        )

    def release(self) -> None:
        """Remove commanded grasp torque and require calibration before reuse."""

        with self._lock:
            # Latch this before touching the bus so a failed release can never
            # leave the ROS interface believing motion is still authorized.
            self._calibrated = False
            self._gripper.release()

    def position_percent(self) -> float:
        with self._lock:
            self._require_calibrated()
            try:
                return float(self._gripper.get_position())
            except Exception:
                # A failed state read can carry a DYNAMIXEL hardware alarm.
                # Latching the uncalibrated state stops periodic bus retries and
                # prevents motion until the fault has been handled explicitly.
                self._calibrated = False
                raise

    def _require_calibrated(self) -> None:
        if not self._calibrated:
            raise GripperNotCalibratedError(
                "EZGripper is not calibrated; call /ezgripper/calibrate first"
            )
