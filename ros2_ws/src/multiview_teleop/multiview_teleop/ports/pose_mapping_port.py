from __future__ import annotations

from typing import Protocol


class PoseMappingPort(Protocol):
    def pixel_to_normalized(
        self,
        camera_id: str,
        u: float,
        v: float,
    ) -> tuple[float, float]: ...

    def base_point_to_camera(
        self,
        camera_id: str,
        point: tuple[float, float, float],
    ) -> tuple[float, float, float]: ...

    def camera_point_to_base(
        self,
        camera_id: str,
        point: tuple[float, float, float],
    ) -> tuple[float, float, float]: ...

    def base_point_to_pixel(
        self,
        camera_id: str,
        point: tuple[float, float, float],
    ) -> tuple[float, float]: ...
