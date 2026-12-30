from __future__ import annotations

from typing import Any

from PyQt6.QtCore import QEvent, QPointF, QRectF, Qt, pyqtSignal
from PyQt6.QtGui import QColor, QFocusEvent, QImage, QKeyEvent, QMouseEvent, QPainter, QPen, QWheelEvent
from PyQt6.QtWidgets import QFrame

from ....domain.camera import CameraDescriptor


class VideoPanel(QFrame):
    pixel_moved = pyqtSignal(float, float, int, int)
    drag_started = pyqtSignal(float, float, int, int)
    drag_moved = pyqtSignal(float, float, int, int)
    drag_ended = pyqtSignal()
    wheel_steps = pyqtSignal(float)
    input_key_pressed = pyqtSignal(str)
    input_key_released = pyqtSignal(str)
    focus_changed = pyqtSignal(bool)
    maximize_requested = pyqtSignal(str)
    restore_requested = pyqtSignal()

    _TITLE_HEIGHT = 28.0

    def __init__(self, descriptor: CameraDescriptor, *, interactive: bool) -> None:
        super().__init__()
        self.setObjectName("videoPanel")
        self._descriptor = descriptor
        self._interactive = interactive
        self._image: QImage | None = None
        self._connected = False
        self._fps = 0.0
        self._status_message = "Waiting for camera"
        self._image_rect = QRectF()
        self._dragging = False
        self._target_marker: tuple[float, float, bool] | None = None
        self.setMinimumSize(240, 150)
        self.setMouseTracking(True)
        self.setFocusPolicy(
            Qt.FocusPolicy.StrongFocus if interactive else Qt.FocusPolicy.ClickFocus
        )

    @property
    def descriptor(self) -> CameraDescriptor:
        return self._descriptor

    def set_interactive(self, interactive: bool) -> None:
        self._dragging = False
        self._interactive = bool(interactive)
        self.clear_target_marker()
        self.setFocusPolicy(
            Qt.FocusPolicy.StrongFocus if interactive else Qt.FocusPolicy.ClickFocus
        )
        self.update()

    def set_frame(self, rgb_frame: Any) -> None:
        if rgb_frame is None or getattr(rgb_frame, "ndim", 0) != 3:
            return
        height, width, channels = rgb_frame.shape
        if channels != 3:
            return
        image = QImage(
            rgb_frame.data,
            int(width),
            int(height),
            int(rgb_frame.strides[0]),
            QImage.Format.Format_RGB888,
        )
        self._image = image.copy()
        self._connected = True
        self._status_message = ""
        self.update()

    def set_camera_status(self, connected: bool, fps: float, message: str) -> None:
        self._connected = bool(connected)
        self._fps = max(0.0, float(fps))
        self._status_message = message
        if not self._connected:
            self._image = None
            self._image_rect = QRectF()
            self._target_marker = None
        self.update()

    def set_target_marker(self, u: float, v: float, valid: bool = True) -> None:
        self._target_marker = (float(u), float(v), bool(valid))
        self.update()

    def clear_target_marker(self) -> None:
        self._target_marker = None
        self.update()

    def paintEvent(self, event: Any) -> None:
        super().paintEvent(event)
        painter = QPainter(self)
        painter.setRenderHint(QPainter.RenderHint.SmoothPixmapTransform, True)
        painter.fillRect(self.rect(), QColor("#0b1016"))
        painter.fillRect(QRectF(0.0, 0.0, self.width(), self._TITLE_HEIGHT), QColor("#17232d"))
        painter.setPen(QColor("#e7edf3"))
        role = self._descriptor.role.upper()
        title = f"{role} · MAIN CONTROL" if self._interactive else f"{role} · PREVIEW"
        painter.drawText(
            QRectF(10.0, 0.0, self.width() - 110.0, self._TITLE_HEIGHT),
            Qt.AlignmentFlag.AlignVCenter | Qt.AlignmentFlag.AlignLeft,
            title,
        )
        painter.setPen(QColor("#79c5f5") if self._connected else QColor("#f07178"))
        fps_text = f"{self._fps:.1f} FPS" if self._connected else "DISCONNECTED"
        painter.drawText(
            QRectF(self.width() - 105.0, 0.0, 95.0, self._TITLE_HEIGHT),
            Qt.AlignmentFlag.AlignVCenter | Qt.AlignmentFlag.AlignRight,
            fps_text,
        )

        body = QRectF(0.0, self._TITLE_HEIGHT, float(self.width()), self.height() - self._TITLE_HEIGHT)
        self._image_rect = QRectF()
        if self._image is not None and not self._image.isNull():
            scale = min(
                body.width() / float(self._image.width()),
                body.height() / float(self._image.height()),
            )
            displayed_width = float(self._image.width()) * scale
            displayed_height = float(self._image.height()) * scale
            offset_x = body.x() + (body.width() - displayed_width) / 2.0
            offset_y = body.y() + (body.height() - displayed_height) / 2.0
            self._image_rect = QRectF(
                offset_x, offset_y, displayed_width, displayed_height
            )
            painter.drawImage(self._image_rect, self._image)
            self._draw_target_marker(painter)
        else:
            painter.setPen(QColor("#8da0af"))
            message = self._status_message or f"No frames from {self._descriptor.device}"
            painter.drawText(body, Qt.AlignmentFlag.AlignCenter, message)
        painter.end()

    def _draw_target_marker(self, painter: QPainter) -> None:
        if self._target_marker is None or self._image is None or self._image_rect.isEmpty():
            return
        u, v, valid = self._target_marker
        x = self._image_rect.x() + u / self._image.width() * self._image_rect.width()
        y = self._image_rect.y() + v / self._image.height() * self._image_rect.height()
        color = QColor("#57d68d") if valid else QColor("#f07178")
        painter.setPen(QPen(color, 2.0))
        painter.drawLine(QPointF(x - 8.0, y), QPointF(x + 8.0, y))
        painter.drawLine(QPointF(x, y - 8.0), QPointF(x, y + 8.0))
        painter.drawEllipse(QPointF(x, y), 4.0, 4.0)

    def _event_pixel(self, position: QPointF) -> tuple[float, float] | None:
        if self._image is None or self._image_rect.isEmpty():
            return None
        if not self._image_rect.contains(position):
            return None
        scale = min(
            self._image_rect.width() / self._image.width(),
            self._image_rect.height() / self._image.height(),
        )
        if scale <= 0.0:
            return None
        u = (position.x() - self._image_rect.x()) / scale
        v = (position.y() - self._image_rect.y()) / scale
        if not (0.0 <= u < self._image.width() and 0.0 <= v < self._image.height()):
            return None
        return u, v

    def mousePressEvent(self, event: QMouseEvent) -> None:
        if self._interactive and event.button() == Qt.MouseButton.LeftButton:
            pixel = self._event_pixel(event.position())
            if pixel is not None:
                self.setFocus(Qt.FocusReason.MouseFocusReason)
                self._dragging = True
                self.drag_started.emit(
                    pixel[0], pixel[1], self._image.width(), self._image.height()
                )
                event.accept()
                return
        super().mousePressEvent(event)

    def mouseMoveEvent(self, event: QMouseEvent) -> None:
        if self._interactive:
            pixel = self._event_pixel(event.position())
            if pixel is not None and self._image is not None:
                self.pixel_moved.emit(
                    pixel[0], pixel[1], self._image.width(), self._image.height()
                )
                if self._dragging:
                    self.drag_moved.emit(
                        pixel[0], pixel[1], self._image.width(), self._image.height()
                    )
            elif self._image is not None:
                self.pixel_moved.emit(
                    -1.0, -1.0, self._image.width(), self._image.height()
                )
        super().mouseMoveEvent(event)

    def mouseReleaseEvent(self, event: QMouseEvent) -> None:
        if self._interactive and event.button() == Qt.MouseButton.LeftButton and self._dragging:
            self._dragging = False
            self.drag_ended.emit()
            event.accept()
            return
        super().mouseReleaseEvent(event)

    def wheelEvent(self, event: QWheelEvent) -> None:
        if self._interactive and self.hasFocus():
            steps = float(event.angleDelta().y()) / 120.0
            if steps != 0.0:
                self.wheel_steps.emit(steps)
                event.accept()
                return
        super().wheelEvent(event)

    def event(self, event: QEvent) -> bool:
        # QWidget normally consumes Tab for focus traversal before keyPressEvent.
        # The interactive camera owns Tab as an explicit gripper-open command.
        if (
            self._interactive
            and event.type() in {QEvent.Type.KeyPress, QEvent.Type.KeyRelease}
            and isinstance(event, QKeyEvent)
            and event.key() == Qt.Key.Key_Tab
        ):
            if not event.isAutoRepeat():
                signal = (
                    self.input_key_pressed
                    if event.type() == QEvent.Type.KeyPress
                    else self.input_key_released
                )
                signal.emit("TAB")
            event.accept()
            return True
        return super().event(event)

    def keyPressEvent(self, event: QKeyEvent) -> None:
        if event.key() == Qt.Key.Key_Escape:
            self.restore_requested.emit()
            event.accept()
            return
        if self._interactive and not event.isAutoRepeat() and event.text():
            self.input_key_pressed.emit(event.text())
            event.accept()
            return
        super().keyPressEvent(event)

    def keyReleaseEvent(self, event: QKeyEvent) -> None:
        if self._interactive and not event.isAutoRepeat() and event.text():
            self.input_key_released.emit(event.text())
            event.accept()
            return
        super().keyReleaseEvent(event)

    def mouseDoubleClickEvent(self, event: QMouseEvent) -> None:
        if not self._interactive and event.button() == Qt.MouseButton.LeftButton:
            self.maximize_requested.emit(self._descriptor.camera_id)
            event.accept()
            return
        super().mouseDoubleClickEvent(event)

    def focusInEvent(self, event: QFocusEvent) -> None:
        self.focus_changed.emit(True)
        super().focusInEvent(event)

    def focusOutEvent(self, event: QFocusEvent) -> None:
        self.focus_changed.emit(False)
        super().focusOutEvent(event)

    def leaveEvent(self, event: Any) -> None:
        if self._interactive and self._image is not None:
            self.pixel_moved.emit(-1.0, -1.0, self._image.width(), self._image.height())
        super().leaveEvent(event)
