"""Pure TCP-frame guard state machine, isolated for deterministic safety tests."""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum
import math


class Observation(Enum):
    VALID = "valid"
    MISMATCH = "mismatch"
    MISSING = "missing"
    STALE = "stale"
    UNCALIBRATED = "uncalibrated"


@dataclass(frozen=True, slots=True)
class GuardDecision:
    valid: bool
    changed: bool
    observation: Observation
    consecutive_mismatches: int


def classify_measurement(
    *,
    authoritative: bool,
    transform_available: bool,
    timestamp_valid: bool = True,
    age_s: float = math.inf,
    translation_error_m: float = math.inf,
    orientation_error_rad: float = math.inf,
    maximum_age_s: float = 0.5,
    translation_tolerance_m: float = 0.002,
    orientation_tolerance_rad: float = math.radians(1.0),
) -> Observation:
    """Classify one TF measurement independently of ROS and wall-clock state."""

    if not authoritative:
        return Observation.UNCALIBRATED
    if not transform_available:
        return Observation.MISSING
    if (
        not timestamp_valid
        or not math.isfinite(age_s)
        or age_s < -0.05
        or age_s > maximum_age_s
    ):
        return Observation.STALE
    if (
        math.isfinite(translation_error_m)
        and math.isfinite(orientation_error_rad)
        and translation_error_m <= translation_tolerance_m
        and orientation_error_rad <= orientation_tolerance_rad
    ):
        return Observation.VALID
    return Observation.MISMATCH


class TcpGuardStateMachine:
    """Qualify startup/recovery and debounce only measured frame mismatches."""

    def __init__(
        self,
        *,
        qualification_s: float = 1.0,
        mismatch_limit: int = 5,
    ) -> None:
        if qualification_s <= 0.0:
            raise ValueError("qualification_s must be positive")
        if mismatch_limit <= 0:
            raise ValueError("mismatch_limit must be positive")
        self.qualification_s = float(qualification_s)
        self.mismatch_limit = int(mismatch_limit)
        self.valid = False
        self._valid_since: float | None = None
        self.consecutive_mismatches = 0

    def update(self, observation: Observation, now: float) -> GuardDecision:
        previous = self.valid
        if observation is Observation.VALID:
            self.consecutive_mismatches = 0
            if self._valid_since is None:
                self._valid_since = float(now)
            if float(now) - self._valid_since >= self.qualification_s:
                self.valid = True
        elif observation is Observation.MISMATCH:
            self._valid_since = None
            self.consecutive_mismatches += 1
            if not self.valid or self.consecutive_mismatches >= self.mismatch_limit:
                self.valid = False
        else:
            # Missing, stale, or uncalibrated data cannot be debounced: there is
            # no current evidence that the commanded physical TCP is safe.
            self._valid_since = None
            self.consecutive_mismatches = 0
            self.valid = False
        return GuardDecision(
            valid=self.valid,
            changed=self.valid != previous,
            observation=observation,
            consecutive_mismatches=self.consecutive_mismatches,
        )
