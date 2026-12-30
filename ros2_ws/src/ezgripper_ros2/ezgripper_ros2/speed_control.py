"""Speed-limited position moves for the pinned Protocol 1.0 SAKE driver."""

from __future__ import annotations

import math
import time
from typing import Any

from libezgripper import Gripper


class SpeedLimitedGripper(Gripper):
    """Keep both travel directions in position mode, including a zero target.

    The vendor's zero-percent command selects torque mode, which ignores the
    MX Moving Speed register. Position mode retains the configured torque limit
    and the vendor's reduced holding effort after reaching a target or contact.
    """

    def __init__(
        self,
        connection: Any,
        name: str,
        servo_ids: list[int],
        *,
        speed_percent_per_s: float,
    ) -> None:
        if not math.isfinite(speed_percent_per_s) or not 1.0 <= speed_percent_per_s <= 100.0:
            raise ValueError("speed_percent_per_s must be within [1, 100]")
        # MX Protocol 1.0: 4096 encoder ticks/rev, 0.114 rpm/speed unit.
        # Round down: register zero means unlimited speed and must never be used.
        self._speed = max(
            1, int(self.GRIP_MAX * speed_percent_per_s / 100.0 * 60.0 / 4096 / 0.114)
        )
        ticks_per_second = self._speed * 0.114 * 4096 / 60.0
        self._motion_timeout_s = 2.0 * self.GRIP_MAX / ticks_per_second + 1.0
        super().__init__(connection, name, servo_ids)

    def goto_position(self, position: float, closing_torque: float) -> None:
        target = self.scale(position, self.GRIP_MAX)
        for servo in self.servos:
            # Stage the current position and bounded speed before switching modes
            # so no stale goal can move the fingers during the transition.
            self._write_target(servo, servo.read_encoder())
            # MX-64 firmware overwrites Goal Position with Present Position and
            # clears Torque Enable here. The requested goal must be written AFTER
            # this switch, including when position mode was already selected.
            servo.write_address(70, [0])
        self.set_max_effort(closing_torque)
        for servo, zero in zip(self.servos, self.zero_positions, strict=True):
            encoder_target = (zero + target) & 0xFFFF
            self._write_target(servo, encoder_target)
            servo.write_address(24, [1])
        try:
            self._wait_for_stop()
        except TimeoutError:
            self.set_max_effort(min(self.TORQUE_HOLD, closing_torque))
            raise
        self.set_max_effort(min(self.TORQUE_HOLD, closing_torque))

    def _write_target(self, servo: Any, encoder_target: int) -> None:
        servo.write_address(
            30,
            [encoder_target & 0xFF, (encoder_target >> 8) & 0xFF,
             self._speed & 0xFF, self._speed >> 8],
        )

    def release(self) -> None:
        for servo in self.servos:
            servo.write_address(70, [0])
            servo.write_address(24, [0])

    def _wait_for_stop(self) -> None:
        start = time.monotonic()
        last_positions = tuple(servo.read_encoder() for servo in self.servos)
        stationary_since = start
        while True:
            time.sleep(0.1)
            positions = tuple(servo.read_encoder() for servo in self.servos)
            now = time.monotonic()
            if positions != last_positions:
                stationary_since = now
                last_positions = positions
            # Watch every servo and allow startup time before declaring contact.
            if now - start >= 0.5 and now - stationary_since >= 0.3:
                return
            if now - start >= self._motion_timeout_s:
                raise TimeoutError("EZGripper did not stop within the motion timeout")
