from __future__ import annotations

from dataclasses import dataclass


@dataclass(frozen=True, slots=True)
class CameraDescriptor:
    camera_id: str
    role: str
    device: str
    width: int
    height: int
    fps: float

    def __post_init__(self) -> None:
        if not self.camera_id.strip() or not self.role.strip() or not self.device.strip():
            raise ValueError("camera identifiers, role, and device must not be empty")
        if self.width <= 0 or self.height <= 0 or self.fps <= 0.0:
            raise ValueError(f"camera {self.camera_id} has invalid capture settings")
