from __future__ import annotations

import logging
import threading
import time
from typing import Any

from ...domain.camera import CameraDescriptor


class OpenCVCameraSource:
    """Real V4L2 camera source. Capture ownership stays with its worker thread."""

    def __init__(self, descriptor: CameraDescriptor) -> None:
        self._descriptor = descriptor
        self._capture: Any | None = None
        self._connected = False
        self._lock = threading.RLock()
        self._logger = logging.getLogger(f"{__name__}.{descriptor.camera_id}")

    def open(self) -> None:
        import cv2

        with self._lock:
            if self._capture is not None:
                return
            capture = cv2.VideoCapture(self._descriptor.device, cv2.CAP_V4L2)
            if not capture.isOpened():
                capture.release()
                raise RuntimeError(f"could not open camera {self._descriptor.device}")
            capture.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
            capture.set(cv2.CAP_PROP_FRAME_WIDTH, self._descriptor.width)
            capture.set(cv2.CAP_PROP_FRAME_HEIGHT, self._descriptor.height)
            capture.set(cv2.CAP_PROP_FPS, self._descriptor.fps)
            capture.set(cv2.CAP_PROP_BUFFERSIZE, 1)
            actual_width = int(capture.get(cv2.CAP_PROP_FRAME_WIDTH))
            actual_height = int(capture.get(cv2.CAP_PROP_FRAME_HEIGHT))
            if (actual_width, actual_height) != (
                self._descriptor.width,
                self._descriptor.height,
            ):
                capture.release()
                raise RuntimeError(
                    f"camera {self._descriptor.device} returned "
                    f"{actual_width}x{actual_height}; calibrated resolution is "
                    f"{self._descriptor.width}x{self._descriptor.height}"
                )
            self._capture = capture
            self._connected = True
            self._logger.info(
                "opened %s at %dx%d %.1f FPS",
                self._descriptor.device,
                actual_width,
                actual_height,
                capture.get(cv2.CAP_PROP_FPS),
            )

    def read_latest(self) -> tuple[Any, float] | None:
        with self._lock:
            capture = self._capture
        if capture is None:
            return None
        success, frame = capture.read()
        timestamp = time.time()
        if not success or frame is None:
            with self._lock:
                self._connected = False
            return None
        height, width = frame.shape[:2]
        if (int(width), int(height)) != (
            self._descriptor.width,
            self._descriptor.height,
        ):
            self._logger.error(
                "camera frame changed to %dx%d; calibrated resolution is %dx%d",
                width,
                height,
                self._descriptor.width,
                self._descriptor.height,
            )
            with self._lock:
                self._connected = False
            return None
        with self._lock:
            self._connected = True
        return frame, timestamp

    def get_descriptor(self) -> CameraDescriptor:
        return self._descriptor

    def is_connected(self) -> bool:
        with self._lock:
            return self._connected

    def close(self) -> None:
        with self._lock:
            capture = self._capture
            self._capture = None
            self._connected = False
        if capture is not None:
            capture.release()
            self._logger.info("released %s", self._descriptor.device)
