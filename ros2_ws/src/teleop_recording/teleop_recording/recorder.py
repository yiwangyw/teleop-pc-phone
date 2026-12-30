from __future__ import annotations

import csv
import logging
import math
import os
import re
import threading
import time
from collections.abc import Sequence
from datetime import datetime
from pathlib import Path
from uuid import uuid4

from .hotkey import RecordingHotkey

DEFAULT_OUTPUT_DIRECTORY = Path(os.getenv("TELEOP_RECORDINGS", "~/.local/share/teleop-fps/recordings")).expanduser()
_LOGGER = logging.getLogger(__name__)


class SessionRecorder:
    """Sample feedback at 50 Hz between Shift+1 (start) and Shift+2 (stop).

    Joint angles are radians in the supplied canonical joint order. The two
    feedback streams retain separate ages; unavailable/stale values are blank.
    Clients can report a logical gripper command separately from feedback.
    """

    def __init__(
        self,
        source: str,
        joint_names: Sequence[str],
        *,
        output_directory: str | Path = DEFAULT_OUTPUT_DIRECTORY,
        sample_hz: float = 50.0,
        joint_timeout_s: float = 0.5,
        gripper_timeout_s: float = 1.0,
        listen_for_hotkey: bool = True,
    ) -> None:
        self.joint_names = tuple(joint_names)
        if not self.joint_names or len(set(self.joint_names)) != len(self.joint_names):
            raise ValueError("recording joint names must be nonempty and unique")
        if not all(isinstance(name, str) and name.strip() for name in self.joint_names):
            raise ValueError("recording joint names must be nonempty strings")
        if not all(math.isfinite(v) and v > 0 for v in (
            sample_hz, joint_timeout_s, gripper_timeout_s,
        )):
            raise ValueError("recording rate and feedback timeouts must be positive")
        self.source = source
        self._period_s = 1.0 / sample_hz
        self._joint_timeout_s = joint_timeout_s
        self._gripper_timeout_s = gripper_timeout_s
        self._lock = threading.Lock()
        self._lifecycle_lock = threading.Lock()
        self._stop = threading.Event()
        self._closed = False
        self._thread: threading.Thread | None = None
        self._stream = None
        self.path: Path | None = None
        self._directory = Path(output_directory).expanduser()
        self._joint: tuple[tuple[float, ...], float | None, float] | None = None
        self._gripper: tuple[float, float] | None = None
        self._gripper_command_closed: bool | None = None
        self.error: Exception | None = None
        self.rows_written = 0
        self.columns = (
            "timestamp", "unix_time_ns", "elapsed_s", "source",
            "joint_source_timestamp_s", "joint_age_s", "joint_valid",
            *(f"{name}_rad" for name in self.joint_names),
            "gripper_position_percent", "gripper_state", "gripper_age_s",
            "gripper_valid", "gripper_command_closed",
        )
        self._hotkey = RecordingHotkey(self.start, self.stop) if listen_for_hotkey else None
        _LOGGER.info("CSV recording is OFF. Press Shift+1 to start, Shift+2 to stop and save.")

    @property
    def recording(self) -> bool:
        with self._lifecycle_lock:
            return self._thread is not None and self._thread.is_alive()

    def start(self) -> bool:
        """Start a new CSV unless already recording; return whether saving is on."""
        with self._lifecycle_lock:
            if self._closed:
                return False
            if self._thread is None or not self._thread.is_alive():
                self._begin_recording()
            return True

    def stop(self) -> None:
        """Finish the active CSV, if any, without closing the shortcut listener."""
        with self._lifecycle_lock:
            self._finish_recording()

    def toggle(self) -> bool:
        """Start a new CSV or finish the active CSV; return whether saving is on."""
        with self._lifecycle_lock:
            if self._closed:
                return False
            if self._thread is not None and self._thread.is_alive():
                self._finish_recording()
                return False
            self._begin_recording()
            return True

    def _begin_recording(self) -> None:
        self._directory.mkdir(parents=True, exist_ok=True)
        source = self.source
        label = re.sub(r"[^A-Za-z0-9_-]+", "_", source).strip("_") or "teleop"
        stamp = datetime.now().astimezone().strftime("%Y%m%d_%H%M%S_%f%z")
        self.path = self._directory / f"teleop_{label}_{stamp}_{uuid4().hex[:8]}.csv"
        self._stream = self.path.open("x", newline="", encoding="utf-8")
        self._started = time.monotonic()
        self._stop.clear()
        self.error = None
        self.rows_written = 0
        try:
            self._writer = csv.writer(self._stream)
            self._writer.writerow(self.columns)
            self._write_snapshot()
            self._stream.flush()
            thread = threading.Thread(
                target=self._run, name=f"csv-recorder-{label}", daemon=True,
            )
            thread.start()
            self._thread = thread
        except BaseException:
            self._stream.close()
            raise
        _LOGGER.info("CSV recording ON at %.1f Hz: %s", 1.0 / self._period_s, self.path)

    def update_joints(
        self,
        names: Sequence[str],
        positions_rad: Sequence[float],
        *,
        source_timestamp_s: float | None = None,
    ) -> bool:
        """Accept complete finite arm feedback, allowing reordered/extra joints."""
        if len(names) != len(positions_rad) or len(set(names)) != len(names):
            return False
        by_name = dict(zip(names, positions_rad))
        try:
            positions = tuple(float(by_name[name]) for name in self.joint_names)
        except (KeyError, TypeError, ValueError):
            return False
        if not all(math.isfinite(value) for value in positions):
            return False
        if source_timestamp_s is not None and not math.isfinite(source_timestamp_s):
            return False
        with self._lock:
            self._joint = positions, source_timestamp_s, time.monotonic()
        return True

    def update_gripper(self, position_percent: float) -> bool:
        """Store measured EZGripper opening: 0% closed, 100% open."""
        value = float(position_percent)
        if not math.isfinite(value):
            return False
        with self._lock:
            self._gripper = value, time.monotonic()
        return True

    def update_gripper_command(self, closed: bool) -> None:
        """Record a logical toggle without inventing measured state."""
        with self._lock:
            self._gripper_command_closed = bool(closed)

    def _snapshot(self) -> list[object]:
        with self._lock:
            joint = self._joint
            gripper = self._gripper
            command_closed = self._gripper_command_closed
            now = time.monotonic()
            wall_ns = time.time_ns()
        joint_age = None if joint is None else max(0.0, now - joint[2])
        joint_valid = joint_age is not None and joint_age <= self._joint_timeout_s
        gripper_age = None if gripper is None else max(0.0, now - gripper[1])
        gripper_valid = gripper_age is not None and gripper_age <= self._gripper_timeout_s
        state = "unknown" if gripper is None else "stale"
        if gripper_valid:
            state = "closed" if gripper[0] <= 5.0 else "open" if gripper[0] >= 95.0 else "partial"
        return [
            datetime.fromtimestamp(wall_ns / 1e9).astimezone().isoformat(timespec="microseconds"),
            wall_ns, now - self._started, self.source,
            None if joint is None else joint[1], joint_age, int(joint_valid),
            *(joint[0] if joint_valid else (None,) * len(self.joint_names)),
            gripper[0] if gripper_valid else None, state, gripper_age,
            int(gripper_valid), None if command_closed is None else int(command_closed),
        ]

    def _write_snapshot(self) -> None:
        self._writer.writerow(self._snapshot())
        self.rows_written += 1

    def _run(self) -> None:
        next_tick = time.monotonic() + self._period_s
        last_flush = time.monotonic()
        try:
            while not self._stop.wait(max(0.0, next_tick - time.monotonic())):
                self._write_snapshot()
                now = time.monotonic()
                if now - last_flush >= 1.0:
                    self._stream.flush()
                    last_flush = now
                next_tick = max(next_tick + self._period_s, now + self._period_s)
            # Include feedback received since the last periodic sample, even for
            # sessions shorter than one sample period.
            self._write_snapshot()
            self._stream.flush()
            os.fsync(self._stream.fileno())
        except Exception as exc:
            self.error = exc
            _LOGGER.exception("CSV recording failed for %s", self.path)
        finally:
            try:
                self._stream.close()
            except Exception as exc:
                self.error = exc
                _LOGGER.exception("CSV close failed for %s", self.path)

    def _finish_recording(self) -> None:
        self._stop.set()
        if self._thread is not None:
            was_recording = self._thread.is_alive()
            self._thread.join()
            if was_recording:
                _LOGGER.info("CSV recording OFF: %s", self.path)

    def close(self) -> None:
        """Release the shortcut and safely finish any active file on process exit."""
        if self._hotkey is not None:
            self._hotkey.close()
        with self._lifecycle_lock:
            if self._closed:
                return
            self._closed = True
            self._finish_recording()

    def __enter__(self) -> SessionRecorder:
        return self

    def __exit__(self, *_exc: object) -> None:
        self.close()
