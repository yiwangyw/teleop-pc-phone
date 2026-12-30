from __future__ import annotations

import math
from dataclasses import dataclass


@dataclass(frozen=True, slots=True)
class JointDescriptor:
    name: str
    display_name: str
    position_min: float
    position_max: float

    def __post_init__(self) -> None:
        if not self.name.strip() or not self.display_name.strip():
            raise ValueError("joint names must not be empty")
        if not math.isfinite(self.position_min) or not math.isfinite(self.position_max):
            raise ValueError(f"joint limits for {self.name} must be finite")
        if self.position_min >= self.position_max:
            raise ValueError(f"joint limits for {self.name} are reversed or equal")


@dataclass(frozen=True, slots=True)
class JointSample:
    names: tuple[str, ...]
    positions: tuple[float, ...]
    velocities: tuple[float, ...] | None
    efforts: tuple[float, ...] | None
    timestamp: float

    def __post_init__(self) -> None:
        count = len(self.names)
        if count == 0 or len(set(self.names)) != count:
            raise ValueError("joint sample names must be non-empty and unique")
        if len(self.positions) != count:
            raise ValueError("joint names and positions have different lengths")
        if self.velocities is not None and len(self.velocities) != count:
            raise ValueError("joint velocities have the wrong length")
        if self.efforts is not None and len(self.efforts) != count:
            raise ValueError("joint efforts have the wrong length")
        values = list(self.positions)
        if self.velocities is not None:
            values.extend(self.velocities)
        if self.efforts is not None:
            values.extend(self.efforts)
        values.append(self.timestamp)
        if not all(math.isfinite(float(value)) for value in values):
            raise ValueError("joint sample contains non-finite values")

    def positions_by_name(self) -> dict[str, float]:
        return dict(zip(self.names, self.positions, strict=True))
