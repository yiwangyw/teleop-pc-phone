from __future__ import annotations

import logging
import threading
import time
from collections import deque
from typing import Any

import cv2
from PyQt6.QtCore import QThread, pyqtSignal

from ....ports.camera_source_port import CameraSourcePort


class CameraWorker(QThread):
    """Own one blocking V4L2 capture and expose only its newest RGB frame."""

    status_changed = pyqtSignal(str, bool, float, str)

    def __init__(self, source: CameraSourcePort) -> None:
        super().__init__()
        self._source = source
        self._descriptor = source.get_descriptor()
        self.setObjectName(f"camera-{self._descriptor.camera_id}")
        self._stop_event = threading.Event()
        self._frame_lock = threading.Lock()
        self._latest_frame: tuple[Any, float, int] | None = None
        self._sequence = 0
        self._logger = logging.getLogger(f"{__name__}.{self._descriptor.camera_id}")

    def take_latest_frame(self) -> tuple[Any, float, int] | None:
        with self._frame_lock:
            frame = self._latest_frame
            self._latest_frame = None
            return frame

    def stop(self) -> None:
        self._stop_event.set()

    def run(self) -> None:
        arrivals: deque[float] = deque(maxlen=120)
        last_report = 0.0
        message = ""
        connected_reported = False
        try:
            while not self._stop_event.is_set():
                if not self._source.is_connected():
                    try:
                        self._source.open()
                        arrivals.clear()
                        connected_reported = True
                        message = ""
                        self.status_changed.emit(
                            self._descriptor.camera_id, True, 0.0, ""
                        )
                    except Exception as exc:
                        message = str(exc)
                        self.status_changed.emit(
                            self._descriptor.camera_id, False, 0.0, message
                        )
                        self._logger.error("camera open failed: %s", exc)
                        self._source.close()
                        self._stop_event.wait(2.0)
                        continue
                item = self._source.read_latest()
                now = time.monotonic()
                if item is None:
                    message = f"read failed: {self._descriptor.device}"
                    self.status_changed.emit(
                        self._descriptor.camera_id, False, 0.0, message
                    )
                    connected_reported = False
                    self._source.close()
                    self._stop_event.wait(0.5)
                    continue
                bgr_frame, timestamp = item
                rgb_frame = cv2.cvtColor(bgr_frame, cv2.COLOR_BGR2RGB)
                self._sequence += 1
                with self._frame_lock:
                    self._latest_frame = (rgb_frame, timestamp, self._sequence)
                arrivals.append(now)
                fps = 0.0
                if len(arrivals) >= 2 and arrivals[-1] > arrivals[0]:
                    fps = (len(arrivals) - 1) / (arrivals[-1] - arrivals[0])
                if now - last_report >= 0.5 or not connected_reported:
                    self.status_changed.emit(
                        self._descriptor.camera_id, True, fps, ""
                    )
                    connected_reported = True
                    last_report = now
        except Exception as exc:
            message = str(exc)
            self._logger.exception("camera worker failed")
            self.status_changed.emit(self._descriptor.camera_id, False, 0.0, message)
        finally:
            self._source.close()
            self.status_changed.emit(
                self._descriptor.camera_id, False, 0.0, message or "camera stopped"
            )
