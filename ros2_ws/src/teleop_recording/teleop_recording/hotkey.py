from __future__ import annotations

import ctypes
import ctypes.util
import logging
import os
import threading
from collections.abc import Callable


_LOGGER = logging.getLogger(__name__)


class _PressGate:
    """Require release of the number key before accepting another Shift chord."""

    def __init__(self, key_down: bool = False) -> None:
        self._key_down = key_down

    def update(self, shift_down: bool, key_down: bool, other_modifier: bool = False) -> bool:
        pressed = key_down and not self._key_down and shift_down and not other_modifier
        self._key_down = key_down
        return pressed


class _X11Keyboard:
    """Read physical key state on a private connection, without grabbing keys."""

    def __init__(self) -> None:
        if not os.environ.get("DISPLAY") or os.environ.get("XDG_SESSION_TYPE") == "wayland":
            raise RuntimeError("Shift+1/Shift+2 recording requires an X11 desktop and DISPLAY")
        library = ctypes.util.find_library("X11")
        if library is None:
            raise RuntimeError("Shift+1/Shift+2 recording requires libX11")
        self._x11 = ctypes.CDLL(library)
        self._x11.XInitThreads.argtypes = []
        self._x11.XInitThreads.restype = ctypes.c_int
        self._x11.XInitThreads()
        self._x11.XOpenDisplay.argtypes = [ctypes.c_char_p]
        self._x11.XOpenDisplay.restype = ctypes.c_void_p
        self._x11.XCloseDisplay.argtypes = [ctypes.c_void_p]
        self._x11.XCloseDisplay.restype = ctypes.c_int
        self._x11.XKeysymToKeycode.argtypes = [ctypes.c_void_p, ctypes.c_ulong]
        self._x11.XKeysymToKeycode.restype = ctypes.c_ubyte
        self._x11.XQueryKeymap.argtypes = [ctypes.c_void_p, ctypes.POINTER(ctypes.c_ubyte)]
        self._x11.XQueryKeymap.restype = ctypes.c_int
        self._display = self._x11.XOpenDisplay(None)
        if not self._display:
            raise RuntimeError("Cannot open DISPLAY for the Shift+1/Shift+2 recording shortcuts")
        # X11 keysyms: 1, 2, left/right Shift, Control, Alt, Super.
        self._codes = tuple(self._x11.XKeysymToKeycode(self._display, symbol) for symbol in (
            0x0031, 0x0032, 0xFFE1, 0xFFE2, 0xFFE3, 0xFFE4, 0xFFE9, 0xFFEA, 0xFFEB, 0xFFEC,
        ))
        self._keys = (ctypes.c_ubyte * 32)()

    def read(self) -> tuple[bool, bool, bool, bool]:
        self._x11.XQueryKeymap(self._display, self._keys)
        down = tuple(bool(code and self._keys[code // 8] & (1 << (code % 8))) for code in self._codes)
        return any(down[2:4]), down[0], down[1], any(down[4:])

    def close(self) -> None:
        self._x11.XCloseDisplay(self._display)


class RecordingHotkey:
    """Start with Shift+1 and stop with Shift+2, across all front ends."""

    def __init__(self, start: Callable[[], object], stop: Callable[[], object]) -> None:
        self._start_recording = start
        self._stop_recording = stop
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, name="recording-hotkey", daemon=True)
        self._thread.start()

    def _run(self) -> None:
        try:
            keyboard = _X11Keyboard()
        except Exception as exc:
            _LOGGER.warning("Recording remains off: %s", exc)
            return
        try:
            # A chord held during startup is not a new press.
            _, one_down, two_down, _ = keyboard.read()
            start_gate = _PressGate(key_down=one_down)
            stop_gate = _PressGate(key_down=two_down)
            while not self._stop.wait(0.01):
                shift_down, one_down, two_down, other_modifier = keyboard.read()
                start_pressed = start_gate.update(shift_down, one_down, other_modifier)
                stop_pressed = stop_gate.update(shift_down, two_down, other_modifier)
                if start_pressed or stop_pressed:
                    try:
                        # Stop takes precedence if both shortcuts are pressed together.
                        if stop_pressed:
                            self._stop_recording()
                        else:
                            self._start_recording()
                    except Exception:
                        _LOGGER.exception(
                            "Could not %s CSV recording with Shift+%s",
                            "stop" if stop_pressed else "start", 2 if stop_pressed else 1,
                        )
        finally:
            keyboard.close()

    def close(self) -> None:
        self._stop.set()
        self._thread.join()
