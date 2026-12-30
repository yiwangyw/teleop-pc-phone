from __future__ import annotations

import math

import pytest

from multiview_teleop.adapters.trajectories.cartesian_path import (
    CartesianTargetSample,
    StreamingCartesianReference,
    quaternion_distance,
)
from multiview_teleop.domain.pose import Pose3D


def pose(
    x: float = 0.0,
    *,
    y: float = 0.0,
    angle_z: float = 0.0,
    stamp: float = 1.0,
) -> Pose3D:
    return Pose3D(
        x=x,
        y=y,
        z=0.3,
        qx=0.0,
        qy=0.0,
        qz=math.sin(angle_z / 2.0),
        qw=math.cos(angle_z / 2.0),
        frame_id="base",
        timestamp=stamp,
    )


def generator(*, window: int = 4) -> StreamingCartesianReference:
    return StreamingCartesianReference(
        rolling_window_size=window,
        reference_rate=100.0,
        target_buffer_delay=0.04,
        catchup_enter_delay=0.08,
        catchup_exit_delay=0.04,
        maximum_command_age=0.15,
        max_position_lead=0.02,
        max_orientation_lead=0.10,
        catchup_rate=2.0,
    )


def sample(value: Pose3D, sequence: int = 1) -> CartesianTargetSample:
    return CartesianTargetSample(value, sequence)


def test_hermite_position_is_continuous_with_nonzero_shared_tangent() -> None:
    value = generator()
    value.start_sequence(1, pose(stamp=0.96), 1.0)
    value.append(sample(pose(0.004, stamp=1.0)))
    value.append(sample(pose(0.006, stamp=1.02)))
    value.append(sample(pose(0.008, stamp=1.04)))

    epsilon = 1e-6
    before = value._pose_at(1.02 - epsilon)
    knot = value._pose_at(1.02)
    after = value._pose_at(1.02 + epsilon)
    left_velocity = (knot.x - before.x) / epsilon
    right_velocity = (after.x - knot.x) / epsilon

    assert knot.x == pytest.approx(0.006)
    assert left_velocity == pytest.approx(right_velocity, rel=2e-3)
    assert left_velocity > 0.0


def test_orientation_uses_shortest_path_slerp() -> None:
    value = generator()
    start = pose(angle_z=math.radians(10.0), stamp=0.96)
    value.start_sequence(1, start, 1.0)
    value.append(sample(pose(angle_z=math.radians(350.0), stamp=1.0)))

    midpoint = value._pose_at(0.98)

    assert quaternion_distance(start.quaternion, midpoint.quaternion) == pytest.approx(
        math.radians(10.0), abs=1e-7
    )


def test_delay_hysteresis_uses_two_times_catchup_progression() -> None:
    value = generator()
    actual = pose(stamp=0.96)
    value.start_sequence(1, actual, 1.0)
    for index in range(4):
        value.append(sample(pose(0.001 * index, stamp=1.0 + 0.02 * index)))

    assert value.window_size == 4
    assert value.buffer_delay == pytest.approx(0.10)

    first = value.advance(actual, 0.01)
    assert first is not None
    assert value.catch_up is True
    assert value.playback_rate == pytest.approx(2.0)
    assert value.buffer_delay == pytest.approx(0.08)

    for _ in range(3):
        actual = value.current_reference
        assert actual is not None
        value.advance(actual, 0.01)

    assert value.buffer_delay == pytest.approx(0.02)
    assert value.catch_up is False


def test_reference_step_is_bounded_by_actual_pose_lead() -> None:
    value = generator()
    actual = pose(stamp=0.96)
    value.start_sequence(1, actual, 1.0)
    value.append(sample(pose(0.20, stamp=1.0)))

    first = value.advance(actual, 0.01)
    assert first is not None
    assert 0.0 < first.x <= 0.0200001

    frozen = value.advance(actual, 0.01)
    assert frozen is not None
    assert frozen.x == pytest.approx(first.x, abs=2e-7)


def test_orientation_lead_also_bounds_phase() -> None:
    value = generator()
    actual = pose(stamp=0.96)
    value.start_sequence(1, actual, 1.0)
    value.append(sample(pose(angle_z=1.0, stamp=1.0)))

    reference = value.advance(actual, 0.01)

    assert reference is not None
    assert quaternion_distance(actual.quaternion, reference.quaternion) <= 0.1000001


def test_stale_future_is_reconnected_without_a_position_jump() -> None:
    value = generator(window=10)
    start = pose(stamp=0.96)
    value.start_sequence(1, start, 1.0)
    value.append(sample(pose(0.01, stamp=1.0)))
    value.append(sample(pose(0.03, stamp=1.20)))

    reference = value.advance(start, 0.01)

    assert reference is not None
    assert reference.x == pytest.approx(start.x)
    assert value.last_rebuild_reason == "stale"
    assert value.window_size == 1
    assert value.buffer_delay == pytest.approx(0.04)


def test_delayed_reverse_replaces_obsolete_future() -> None:
    value = generator(window=10)
    start = pose(stamp=0.96)
    value.start_sequence(1, start, 1.0)
    value.append(sample(pose(0.01, stamp=1.0)))
    value.append(sample(pose(0.02, stamp=1.02)))
    value.append(sample(pose(0.03, stamp=1.10)))

    rebuilt = value.append(sample(pose(0.015, stamp=1.12)))

    assert rebuilt is True
    assert value.last_rebuild_reason == "reverse"
    assert value.current_reference is not None
    assert value.current_reference.x == pytest.approx(start.x)
    assert value.window_size == 1


def test_window_capacity_keeps_only_a_connector_to_newest_target() -> None:
    value = generator()
    start = pose(stamp=0.96)
    value.start_sequence(1, start, 1.0)
    rebuilt = False
    for index in range(5):
        rebuilt = value.append(
            sample(pose(0.001 * index, stamp=1.0 + 0.02 * index))
        )

    assert rebuilt is True
    assert value.last_rebuild_reason == "window_capacity"
    assert value.window_size == 1
    assert value.current_reference is not None
    assert value.current_reference.x == pytest.approx(start.x)


def test_new_sequence_discards_old_future_and_keeps_current_reference() -> None:
    value = generator()
    actual = pose(stamp=0.96)
    value.start_sequence(1, actual, 1.0)
    value.append(sample(pose(0.01, stamp=1.0)))
    current = value.advance(actual, 0.01)
    assert current is not None

    value.start_sequence(2, current, 2.0)
    value.append(sample(pose(-0.01, stamp=2.0), sequence=2))

    assert value.sequence_id == 2
    assert value.current_reference is not None
    assert value.current_reference.x == pytest.approx(current.x)
    with pytest.raises(ValueError, match="active sequence"):
        value.append(sample(pose(0.02, stamp=2.02), sequence=1))


def test_non_increasing_sample_timestamp_is_rejected() -> None:
    value = generator()
    value.start_sequence(1, pose(stamp=0.96), 1.0)
    value.append(sample(pose(0.001, stamp=1.0)))

    with pytest.raises(ValueError, match="increase"):
        value.append(sample(pose(0.002, stamp=1.0)))


def test_ten_sample_window_reaches_age_limit_before_capacity_with_slow_robot():
    value = generator(window=10)
    actual = pose(stamp=0.96)
    value.start_sequence(1, actual, 1.0)
    stale_rebuilds = 0
    for index in range(80):
        value.append(sample(pose(0.004 * index, stamp=1.0 + 0.02 * index)))
        assert value.last_rebuild_reason != "window_capacity"
        for _ in range(2):
            reference = value.advance(actual, 0.01)
            stale_rebuilds += value.last_rebuild_reason == "stale"
            assert reference is not None
            assert abs(reference.x - actual.x) <= 0.0200001
            actual = pose(min(reference.x, actual.x + 0.0004), stamp=reference.timestamp)
    assert stale_rebuilds > 0
