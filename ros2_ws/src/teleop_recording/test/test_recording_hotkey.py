import threading
import time

import pytest

from teleop_recording import SessionRecorder
from teleop_recording.hotkey import _PressGate


@pytest.mark.parametrize("modifier", [False, True])
def test_shift_chord_requires_a_new_number_key_press(modifier):
    gate = _PressGate()
    assert not gate.update(True, False)
    assert gate.update(True, True, modifier) is (not modifier)
    for _ in range(100):
        assert not gate.update(True, True)
    # Releasing/repressing Shift while holding the number key must not fire again.
    assert not gate.update(False, True)
    assert not gate.update(True, True)
    assert not gate.update(True, False)
    assert gate.update(True, True)


def test_bare_number_or_chord_held_at_startup_does_not_fire():
    gate = _PressGate(key_down=True)
    assert not gate.update(True, True)
    assert not gate.update(False, False)
    assert not gate.update(False, True)
    assert not gate.update(True, True)
    assert not gate.update(False, False)
    assert gate.update(True, True)


def test_listener_starts_stops_recorder_and_releases_keyboard(tmp_path, monkeypatch):
    ready = threading.Event()
    class Keyboard:
        state = (False, False, False, False)
        closed = False

        def read(self):
            state = self.state
            ready.set()
            return state

        def close(self):
            self.closed = True

    keyboard = Keyboard()
    monkeypatch.setattr("teleop_recording.hotkey._X11Keyboard", lambda: keyboard)
    with SessionRecorder("hotkey", ("j",), output_directory=tmp_path) as recorder:
        assert ready.wait(1.0)
        assert recorder.path is None
        keyboard.state = (True, True, False, False)
        deadline = time.monotonic() + 2.0
        while not recorder.recording and time.monotonic() < deadline:
            time.sleep(0.01)
        assert recorder.recording
        first_path = recorder.path
        time.sleep(0.06)
        assert recorder.recording
        keyboard.state = (True, False, False, False)
        time.sleep(0.04)
        keyboard.state = (True, True, False, False)
        time.sleep(0.06)
        assert recorder.recording
        assert recorder.path == first_path
        # Shift+2 stops even while Shift+1 remains held.
        keyboard.state = (True, True, True, False)
        deadline = time.monotonic() + 2.0
        while recorder.recording and time.monotonic() < deadline:
            time.sleep(0.01)
        assert not recorder.recording
        assert recorder._stream.closed
        time.sleep(0.04)
        assert not recorder.recording
        keyboard.state = (True, False, False, False)
        time.sleep(0.04)
        keyboard.state = (True, False, True, False)
        time.sleep(0.06)
        assert not recorder.recording
        assert recorder.path == first_path
    assert keyboard.closed
    assert not recorder._hotkey._thread.is_alive()
    assert len(list(tmp_path.glob("*.csv"))) == 1


def test_missing_display_leaves_recording_off(tmp_path, monkeypatch, caplog):
    monkeypatch.delenv("DISPLAY", raising=False)
    with SessionRecorder("headless", ("j",), output_directory=tmp_path) as recorder:
        recorder._hotkey._thread.join(timeout=2.0)
        assert not recorder._hotkey._thread.is_alive()
        assert not recorder.recording
        assert recorder.path is None
    assert "Recording remains off" in caplog.text
    assert not list(tmp_path.glob("*.csv"))
