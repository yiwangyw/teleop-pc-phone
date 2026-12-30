import math

import pytest

from teleop_fps_external_calibration.confirmed_moveit_sampler import (
    ConfirmedMoveItSampler,
)


def test_angular_distance_handles_wrapped_joint_positions():
    distance = ConfirmedMoveItSampler._angular_distance(
        math.radians(179.0),
        math.radians(-179.0),
    )

    assert math.degrees(distance) == pytest.approx(2.0)


def test_angular_distance_is_unsigned():
    forward = ConfirmedMoveItSampler._angular_distance(0.2, -0.1)
    reverse = ConfirmedMoveItSampler._angular_distance(-0.1, 0.2)

    assert forward == pytest.approx(0.3)
    assert reverse == pytest.approx(forward)
