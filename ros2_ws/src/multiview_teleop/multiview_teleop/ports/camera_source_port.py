from __future__ import annotations

from typing import Any, Protocol

from ..domain.camera import CameraDescriptor


class CameraSourcePort(Protocol):
    def open(self) -> None: ...

    def read_latest(self) -> tuple[Any, float] | None: ...

    def get_descriptor(self) -> CameraDescriptor: ...

    def is_connected(self) -> bool: ...

    def close(self) -> None: ...
