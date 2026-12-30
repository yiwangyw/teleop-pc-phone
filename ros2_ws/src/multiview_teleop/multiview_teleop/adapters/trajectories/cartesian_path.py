from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass, replace

from ...domain.pose import Pose3D, normalize_quaternion


_DISTANCE_EPSILON = 1e-12
_BISECTION_STEPS = 24


@dataclass(frozen=True, slots=True)
class CartesianTargetSample:
    """One immutable raw target received from the 50 Hz input stream."""

    pose: Pose3D
    input_sequence_id: int

    def __post_init__(self) -> None:
        if self.input_sequence_id < 0:
            raise ValueError("input_sequence_id must be non-negative")


class StreamingCartesianReference:
    """Generate a bounded, continuous Cartesian reference from streaming poses.

    Source timestamps define the playback phase. Position uses time-aware cubic
    Hermite interpolation (the Catmull--Rom tangent construction), while
    orientation uses shortest-path quaternion SLERP. The class owns only the
    small active control window; the raw ROS topic remains the recording source.
    """

    def __init__(
        self,
        *,
        rolling_window_size: int,
        reference_rate: float,
        target_buffer_delay: float,
        catchup_enter_delay: float,
        catchup_exit_delay: float,
        maximum_command_age: float,
        max_position_lead: float,
        max_orientation_lead: float,
        catchup_rate: float,
    ) -> None:
        positive_values = (
            reference_rate,
            target_buffer_delay,
            catchup_enter_delay,
            maximum_command_age,
            max_position_lead,
            max_orientation_lead,
            catchup_rate,
        )
        if not all(math.isfinite(value) and value > 0.0 for value in positive_values):
            raise ValueError("reference timing and lead limits must be positive")
        if rolling_window_size < 2:
            raise ValueError("rolling_window_size must be at least two")
        if not math.isfinite(catchup_exit_delay) or catchup_exit_delay < 0.0:
            raise ValueError("catchup_exit_delay must be non-negative")
        if catchup_exit_delay >= catchup_enter_delay:
            raise ValueError("catch-up thresholds must satisfy exit < enter")
        if target_buffer_delay > catchup_enter_delay:
            raise ValueError("target_buffer_delay must not exceed catchup_enter_delay")
        if maximum_command_age <= catchup_enter_delay:
            raise ValueError("maximum_command_age must exceed catchup_enter_delay")
        if catchup_rate < 1.0:
            raise ValueError("catchup_rate must be at least 1.0")

        self._window_limit = int(rolling_window_size)
        self._reference_period = 1.0 / float(reference_rate)
        self._target_delay = float(target_buffer_delay)
        self._catchup_enter = float(catchup_enter_delay)
        self._catchup_exit = float(catchup_exit_delay)
        self._maximum_age = float(maximum_command_age)
        self._max_position_lead = float(max_position_lead)
        self._max_orientation_lead = float(max_orientation_lead)
        self._catchup_rate = float(catchup_rate)

        self._knots: deque[Pose3D] = deque()
        self._phase: float | None = None
        self._reference: Pose3D | None = None
        self._sequence_id: int | None = None
        self._last_input_pose: Pose3D | None = None
        self._last_input_stamp: float | None = None
        self._catch_up = False
        self._last_rebuild_reason: str | None = None

    @property
    def sequence_id(self) -> int | None:
        return self._sequence_id

    @property
    def catch_up(self) -> bool:
        return self._catch_up

    @property
    def playback_rate(self) -> float:
        return self._catchup_rate if self._catch_up else 1.0

    @property
    def buffer_delay(self) -> float:
        if self._phase is None or not self._knots:
            return 0.0
        return max(0.0, self._knots[-1].timestamp - self._phase)

    @property
    def window_size(self) -> int:
        return self._future_knot_count()

    @property
    def current_reference(self) -> Pose3D | None:
        return self._reference

    @property
    def last_rebuild_reason(self) -> str | None:
        return self._last_rebuild_reason

    @property
    def reference_period(self) -> float:
        return self._reference_period

    def start_sequence(
        self, sequence_id: int, start_pose: Pose3D, first_source_time: float
    ) -> None:
        if sequence_id < 0:
            raise ValueError("sequence_id must be non-negative")
        source_time = float(first_source_time)
        if not math.isfinite(source_time):
            raise ValueError("first source time must be finite")
        phase = source_time - self._target_delay
        anchor = replace(start_pose, timestamp=phase)
        self._knots.clear()
        self._knots.append(anchor)
        self._phase = phase
        self._reference = anchor
        self._sequence_id = int(sequence_id)
        self._last_input_pose = None
        self._last_input_stamp = None
        self._catch_up = False
        self._last_rebuild_reason = "new_sequence"

    def stop(self) -> None:
        self._knots.clear()
        self._phase = None
        self._reference = None
        self._sequence_id = None
        self._last_input_pose = None
        self._last_input_stamp = None
        self._catch_up = False
        self._last_rebuild_reason = None

    def append(self, sample: CartesianTargetSample) -> bool:
        """Append a valid input sample; return true when future intent was rebuilt."""

        if self._sequence_id is None or self._reference is None or self._phase is None:
            raise RuntimeError("start_sequence must be called before append")
        if sample.input_sequence_id != self._sequence_id:
            raise ValueError("sample sequence does not match the active sequence")
        if sample.pose.frame_id != self._reference.frame_id:
            raise ValueError("sample frame does not match the active Cartesian frame")
        if self._last_input_stamp is not None:
            interval = sample.pose.timestamp - self._last_input_stamp
            if not math.isfinite(interval) or interval <= 0.0:
                raise ValueError("sample timestamps must increase within a sequence")

        rebuilt = False
        if self._should_reverse(sample.pose):
            self._reconnect(sample.pose, "reverse")
            rebuilt = True
        else:
            self._knots.append(sample.pose)
            self._trim_consumed()
            if self._future_knot_count() > self._window_limit:
                self._reconnect(sample.pose, "window_capacity")
                rebuilt = True

        self._last_input_pose = sample.pose
        self._last_input_stamp = sample.pose.timestamp
        return rebuilt

    def advance(self, actual_pose: Pose3D, elapsed: float | None = None) -> Pose3D | None:
        """Advance playback within lead bounds and return the current reference."""

        if self._reference is None or self._phase is None or len(self._knots) < 2:
            return self._reference
        if actual_pose.frame_id != self._reference.frame_id:
            raise ValueError("actual pose frame does not match the Cartesian reference")
        step = self._reference_period if elapsed is None else float(elapsed)
        if not math.isfinite(step) or step < 0.0:
            raise ValueError("elapsed reference time must be finite and non-negative")

        self._last_rebuild_reason = None
        if self.buffer_delay > self._maximum_age:
            newest = self._knots[-1]
            self._reconnect(newest, "stale")
            return self._reference

        self._update_catch_up()
        newest_time = self._knots[-1].timestamp
        if self._phase >= newest_time - _DISTANCE_EPSILON:
            self._phase = newest_time
            self._reference = self._pose_at(newest_time)
            self._trim_consumed()
            self._update_catch_up()
            return self._reference
        if not self._within_lead(self._reference, actual_pose):
            return self._reference

        desired_phase = min(newest_time, self._phase + step * self.playback_rate)
        desired_pose = self._pose_at(desired_phase)
        if self._within_lead(desired_pose, actual_pose):
            accepted_phase = desired_phase
            accepted_pose = desired_pose
        else:
            low = self._phase
            high = desired_phase
            accepted_phase = low
            accepted_pose = self._reference
            for _ in range(_BISECTION_STEPS):
                middle = 0.5 * (low + high)
                candidate = self._pose_at(middle)
                if self._within_lead(candidate, actual_pose):
                    low = middle
                    accepted_phase = middle
                    accepted_pose = candidate
                else:
                    high = middle

        self._phase = accepted_phase
        self._reference = accepted_pose
        self._trim_consumed()
        self._update_catch_up()
        return self._reference

    def _should_reverse(self, newest: Pose3D) -> bool:
        if (
            self._last_input_pose is None
            or not self._knots
            or self.buffer_delay < self._catchup_enter
        ):
            return False
        new_motion = _position_delta(self._last_input_pose, newest)
        buffered_motion = _position_delta(self._reference, self._knots[-1])
        if _vector_norm(new_motion) <= _DISTANCE_EPSILON:
            return False
        if _vector_norm(buffered_motion) <= _DISTANCE_EPSILON:
            return False
        return _dot(new_motion, buffered_motion) < 0.0

    def _reconnect(self, newest: Pose3D, reason: str) -> None:
        if self._reference is None:
            raise RuntimeError("cannot reconnect without a current reference")
        anchor_time = newest.timestamp - self._target_delay
        anchor = replace(self._reference, timestamp=anchor_time)
        self._knots.clear()
        self._knots.extend((anchor, newest))
        self._phase = anchor_time
        self._reference = anchor
        self._catch_up = False
        self._last_rebuild_reason = reason

    def _update_catch_up(self) -> None:
        delay = self.buffer_delay
        if not self._catch_up and delay >= self._catchup_enter:
            self._catch_up = True
        elif self._catch_up and delay < self._catchup_exit:
            self._catch_up = False

    def _trim_consumed(self) -> None:
        if self._phase is None:
            return
        while len(self._knots) >= 3 and self._phase >= self._knots[2].timestamp:
            self._knots.popleft()

    def _future_knot_count(self) -> int:
        if self._phase is None:
            return 0
        return sum(knot.timestamp > self._phase for knot in self._knots)

    def _pose_at(self, phase: float) -> Pose3D:
        knots = tuple(self._knots)
        if not knots:
            raise RuntimeError("Cartesian reference window is empty")
        if phase <= knots[0].timestamp:
            return replace(knots[0], timestamp=phase)
        if phase >= knots[-1].timestamp:
            return replace(knots[-1], timestamp=phase)

        segment = 0
        for index in range(len(knots) - 1):
            if phase <= knots[index + 1].timestamp:
                segment = index
                break
        start = knots[segment]
        end = knots[segment + 1]
        duration = end.timestamp - start.timestamp
        if duration <= 0.0:
            raise RuntimeError("Cartesian reference knots are not time ordered")
        value = max(0.0, min(1.0, (phase - start.timestamp) / duration))

        start_tangent = _position_tangent(knots, segment)
        end_tangent = _position_tangent(knots, segment + 1)
        h00 = 2.0 * value**3 - 3.0 * value**2 + 1.0
        h10 = value**3 - 2.0 * value**2 + value
        h01 = -2.0 * value**3 + 3.0 * value**2
        h11 = value**3 - value**2
        position = tuple(
            h00 * first
            + h10 * duration * first_tangent
            + h01 * second
            + h11 * duration * second_tangent
            for first, first_tangent, second, second_tangent in zip(
                (start.x, start.y, start.z),
                start_tangent,
                (end.x, end.y, end.z),
                end_tangent,
                strict=True,
            )
        )
        quaternion = slerp(start.quaternion, end.quaternion, value)
        return Pose3D(
            x=position[0],
            y=position[1],
            z=position[2],
            qx=quaternion[0],
            qy=quaternion[1],
            qz=quaternion[2],
            qw=quaternion[3],
            frame_id=start.frame_id,
            timestamp=phase,
        )

    def _within_lead(self, reference: Pose3D, actual: Pose3D) -> bool:
        return (
            position_distance(reference, actual) <= self._max_position_lead
            and quaternion_distance(reference.quaternion, actual.quaternion)
            <= self._max_orientation_lead
        )


def _position_tangent(knots: tuple[Pose3D, ...], index: int) -> tuple[float, float, float]:
    if len(knots) < 2:
        return 0.0, 0.0, 0.0
    if index <= 0:
        before, after = knots[0], knots[1]
    elif index >= len(knots) - 1:
        before, after = knots[-2], knots[-1]
    else:
        before, after = knots[index - 1], knots[index + 1]
    duration = after.timestamp - before.timestamp
    if duration <= 0.0:
        raise RuntimeError("Cartesian reference knots are not time ordered")
    return tuple(value / duration for value in _position_delta(before, after))


def _position_delta(first: Pose3D, second: Pose3D) -> tuple[float, float, float]:
    return second.x - first.x, second.y - first.y, second.z - first.z


def _vector_norm(vector: tuple[float, float, float]) -> float:
    return math.sqrt(sum(value * value for value in vector))


def _dot(
    first: tuple[float, float, float], second: tuple[float, float, float]
) -> float:
    return sum(a * b for a, b in zip(first, second, strict=True))


def position_distance(first: Pose3D, second: Pose3D) -> float:
    return _vector_norm(_position_delta(first, second))


def quaternion_distance(
    first_xyzw: tuple[float, float, float, float],
    second_xyzw: tuple[float, float, float, float],
) -> float:
    first = normalize_quaternion(first_xyzw)
    second = normalize_quaternion(second_xyzw)
    cosine = min(1.0, abs(sum(a * b for a, b in zip(first, second, strict=True))))
    return 2.0 * math.acos(cosine)


def slerp(
    start_xyzw: tuple[float, float, float, float],
    end_xyzw: tuple[float, float, float, float],
    fraction: float,
) -> tuple[float, float, float, float]:
    start = normalize_quaternion(start_xyzw)
    end = normalize_quaternion(end_xyzw)
    dot = sum(a * b for a, b in zip(start, end, strict=True))
    if dot < 0.0:
        end = tuple(-value for value in end)
        dot = -dot
    dot = min(1.0, max(-1.0, dot))
    value = max(0.0, min(1.0, float(fraction)))
    if dot > 0.9995:
        return normalize_quaternion(
            tuple(
                first + (second - first) * value
                for first, second in zip(start, end, strict=True)
            )
        )
    angle = math.acos(dot)
    sine = math.sin(angle)
    first_weight = math.sin((1.0 - value) * angle) / sine
    second_weight = math.sin(value * angle) / sine
    return normalize_quaternion(
        tuple(
            first_weight * first + second_weight * second
            for first, second in zip(start, end, strict=True)
        )
    )
