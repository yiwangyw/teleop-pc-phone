"""Display annotated camera frames without OpenCV HighGUI support."""

from __future__ import annotations

import numpy as np
from PyQt6.QtCore import QRect, Qt
from PyQt6.QtGui import QImage, QKeyEvent, QPainter, QPaintEvent
from PyQt6.QtWidgets import QApplication, QWidget


class _PreviewWindow(QWidget):
    def __init__(self, title: str) -> None:
        super().__init__()
        self.setWindowTitle(title)
        self.resize(1280, 720)
        self.setMinimumSize(320, 180)
        self._image = QImage()

    def set_frame(self, frame: np.ndarray) -> None:
        frame = np.ascontiguousarray(frame)
        height, width, _channels = frame.shape
        # Detach from the capture buffer before the next frame reuses it.
        self._image = QImage(
            frame.data,
            width,
            height,
            frame.strides[0],
            QImage.Format.Format_BGR888,
        ).copy()
        self.update()

    def paintEvent(self, _event: QPaintEvent) -> None:
        painter = QPainter(self)
        painter.fillRect(self.rect(), Qt.GlobalColor.black)
        if not self._image.isNull():
            size = self._image.size().scaled(
                self.size(), Qt.AspectRatioMode.KeepAspectRatio
            )
            target = QRect(0, 0, size.width(), size.height())
            target.moveCenter(self.rect().center())
            painter.setRenderHint(QPainter.RenderHint.SmoothPixmapTransform)
            painter.drawImage(target, self._image)
        painter.end()

    def keyPressEvent(self, event: QKeyEvent) -> None:
        if event.key() in (Qt.Key.Key_Q, Qt.Key.Key_Escape):
            self.close()
        else:
            super().keyPressEvent(event)


class FramePreview:
    """A preview whose Qt events are pumped by the ROS timer on the main thread."""

    def __init__(self, title: str) -> None:
        # ROS arguments must not be passed to Qt. Keep the application alive
        # for the lifetime of the window without starting a second event loop.
        self._application = QApplication.instance() or QApplication([])
        self._window = _PreviewWindow(title)
        self._window.show()

    def process_events(self) -> bool:
        """Return false after q, Escape, or the window's close button."""
        self._application.processEvents()
        return self._window.isVisible()

    def show_frame(self, frame: np.ndarray) -> None:
        self._window.set_frame(frame)

    def close(self) -> None:
        self._window.close()
        self._application.processEvents()
