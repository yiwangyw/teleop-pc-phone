import math

import pytest

from ezgripper_description.frame_math import (
    average_transforms,
    quaternion_angular_distance,
    quaternion_to_rpy,
)


def test_average_transform_handles_equivalent_quaternion_signs() -> None:
    translation, quaternion, translation_spread, orientation_spread = average_transforms(
        [(0.0, 0.0, 0.2), (0.0001, 0.0, 0.2)],
        [(0.0, 0.0, 0.0, 1.0), (0.0, 0.0, 0.0, -1.0)],
    )
    assert translation == pytest.approx((0.00005, 0.0, 0.2))
    assert quaternion == pytest.approx((0.0, 0.0, 0.0, 1.0))
    assert translation_spread == pytest.approx(0.0001)
    assert orientation_spread == pytest.approx(0.0)


def test_quaternion_distance_and_rpy_preserve_full_orientation() -> None:
    half = math.sqrt(0.5)
    quaternion = (0.0, 0.0, half, half)
    assert quaternion_angular_distance(quaternion, (0.0, 0.0, 0.0, 1.0)) == pytest.approx(
        math.pi / 2.0
    )
    assert quaternion_to_rpy(quaternion) == pytest.approx((0.0, 0.0, math.pi / 2.0))
