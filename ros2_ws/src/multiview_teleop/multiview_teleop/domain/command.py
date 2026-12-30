from __future__ import annotations

import time
from dataclasses import dataclass


@dataclass(frozen=True, slots=True)
class CommandResult:
    accepted: bool
    status: str
    message: str
    timestamp: float

    @classmethod
    def accepted_result(cls, status: str, message: str = "") -> "CommandResult":
        return cls(True, status, message, time.time())

    @classmethod
    def rejected(cls, status: str, message: str) -> "CommandResult":
        return cls(False, status, message, time.time())
