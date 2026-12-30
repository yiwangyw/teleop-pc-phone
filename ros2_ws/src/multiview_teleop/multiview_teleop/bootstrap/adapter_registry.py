from __future__ import annotations

from collections.abc import Callable, Mapping
from typing import Any

from ..domain.robot import RobotDescriptor

AdapterFactory = Callable[[RobotDescriptor, Mapping[str, Any]], Any]


class AdapterRegistry:
    def __init__(self) -> None:
        self._factories: dict[str, AdapterFactory] = {}

    def register(self, backend_name: str, factory: AdapterFactory) -> None:
        normalized = backend_name.strip()
        if not normalized:
            raise ValueError("backend name must not be empty")
        if normalized in self._factories:
            raise ValueError(f"robot backend {normalized!r} is already registered")
        self._factories[normalized] = factory

    def create(
        self,
        backend_name: str,
        descriptor: RobotDescriptor,
        settings: Mapping[str, Any],
    ) -> Any:
        try:
            factory = self._factories[backend_name]
        except KeyError as exc:
            available = ", ".join(sorted(self._factories)) or "none"
            raise ValueError(
                f"robot backend {backend_name!r} is not registered; available: {available}"
            ) from exc
        return factory(descriptor, settings)
