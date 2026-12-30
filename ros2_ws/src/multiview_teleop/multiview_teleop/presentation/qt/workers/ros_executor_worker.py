from __future__ import annotations

import logging
import threading
from collections.abc import Callable

from PyQt6.QtCore import QThread, pyqtSignal


class RosExecutorWorker(QThread):
    failed = pyqtSignal(str)

    def __init__(self, spin: Callable[[threading.Event], None]) -> None:
        super().__init__()
        self.setObjectName("ros2-executor")
        self._spin = spin
        self._stop_event = threading.Event()
        self._logger = logging.getLogger(__name__)

    def stop(self) -> None:
        self._stop_event.set()

    def run(self) -> None:
        try:
            self._spin(self._stop_event)
        except Exception as exc:
            self._logger.exception("ROS executor worker failed")
            self.failed.emit(str(exc))
