from types import SimpleNamespace
from unittest.mock import Mock

import cv2
import numpy as np
import pytest
from PyQt6.QtCore import Qt
from PyQt6.QtTest import QTest
from PyQt6.QtWidgets import QApplication

from teleop_fps_external_calibration.apriltag_tf_tracker import AprilTagTfTracker
from teleop_fps_external_calibration.frame_preview import FramePreview


@pytest.fixture(scope="module")
def qt_application():
    application = QApplication.instance() or QApplication([])
    yield application


@pytest.fixture
def preview(qt_application, monkeypatch):
    def unsupported(*_args, **_kwargs):
        raise AssertionError("the preview must work without OpenCV HighGUI")

    for name in ("namedWindow", "resizeWindow", "imshow", "waitKey", "destroyWindow"):
        monkeypatch.setattr(cv2, name, unsupported)
    window = FramePreview("Tracker preview test")
    yield window
    window.close()


def test_preview_preserves_colors_aspect_ratio_and_frame_ownership(preview):
    # A non-contiguous capture view exercises image stride handling too.
    frame = np.zeros((4, 16, 3), dtype=np.uint8)[:, ::2]
    frame[:, :4] = (0, 0, 255)
    frame[:, 4:] = (255, 0, 0)
    preview.show_frame(frame)
    frame[:] = 0
    preview._window.resize(640, 480)
    assert preview.process_events()

    rendered = preview._window.grab().toImage()
    assert rendered.pixelColor(100, 240).getRgb() == (255, 0, 0, 255)
    assert rendered.pixelColor(540, 240).getRgb() == (0, 0, 255, 255)
    assert rendered.pixelColor(320, 10).getRgb() == (0, 0, 0, 255)


@pytest.mark.parametrize("key", [Qt.Key.Key_Q, Qt.Key.Key_Escape, None])
def test_preview_reports_keyboard_and_window_close(preview, key):
    assert preview.process_events()
    if key is None:
        preview._window.close()
    else:
        QTest.keyClick(preview._window, key)
    assert not preview.process_events()


def test_tracker_can_close_preview_after_camera_disconnect(preview, monkeypatch):
    shutdown = Mock()
    monkeypatch.setattr(
        "teleop_fps_external_calibration.apriltag_tf_tracker.rclpy.try_shutdown",
        shutdown,
    )
    tracker = SimpleNamespace(
        preview=preview,
        capture=SimpleNamespace(read=Mock(return_value=(False, None))),
        _publish_status=Mock(),
    )
    AprilTagTfTracker._process_frame(tracker)
    assert tracker.last_status == "camera frame read failed"
    tracker._publish_status.assert_called_once()
    shutdown.assert_not_called()

    QTest.keyClick(preview._window, Qt.Key.Key_Escape)
    AprilTagTfTracker._process_frame(tracker)
    shutdown.assert_called_once()
    tracker.capture.read.assert_called_once()
