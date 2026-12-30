import math

import numpy as np
import pytest

from teleop_fps_external_calibration.geometry import (
    calibration_orientation_targets,
    multiply_quaternions_xyzw,
    rotation_matrix_to_quaternion_xyzw,
    tag_object_points,
)


def test_tag_object_points_use_exact_80_mm_outer_square():
    points = tag_object_points(0.080)

    assert points.shape == (4, 3)
    assert np.allclose(points[:, 2], 0.0)
    assert np.allclose(points[0], [-0.040, 0.040, 0.0])
    assert np.allclose(points[2], [0.040, -0.040, 0.0])
    assert np.linalg.norm(points[1] - points[0]) == pytest.approx(0.080)


def test_orientation_sequence_has_reference_and_twelve_local_rotations():
    targets = calibration_orientation_targets((0.0, 0.0, 0.0, 1.0), (15.0, 30.0))

    assert len(targets) == 13
    assert targets[0].label == "reference"
    assert {target.label for target in targets[1:]} == {
        "roll +15 deg",
        "roll -15 deg",
        "roll +30 deg",
        "roll -30 deg",
        "pitch +15 deg",
        "pitch -15 deg",
        "pitch +30 deg",
        "pitch -30 deg",
        "yaw +15 deg",
        "yaw -15 deg",
        "yaw +30 deg",
        "yaw -30 deg",
    }
    assert all(np.linalg.norm(target.quaternion_xyzw) == pytest.approx(1.0) for target in targets)


def test_quaternion_composition_applies_rotation_in_local_frame():
    half_turn_z = (0.0, 0.0, 1.0, 0.0)
    quarter_turn_x = (math.sqrt(0.5), 0.0, 0.0, math.sqrt(0.5))

    composed = multiply_quaternions_xyzw(half_turn_z, quarter_turn_x)

    assert np.allclose(
        composed,
        (0.0, math.sqrt(0.5), math.sqrt(0.5), 0.0),
        atol=1e-12,
    )


@pytest.mark.parametrize(
    "matrix,expected",
    [
        (np.eye(3), (0.0, 0.0, 0.0, 1.0)),
        (
            np.diag([1.0, -1.0, -1.0]),
            (1.0, 0.0, 0.0, 0.0),
        ),
    ],
)
def test_rotation_matrix_conversion(matrix, expected):
    actual = rotation_matrix_to_quaternion_xyzw(matrix)
    assert np.allclose(actual, expected, atol=1e-12) or np.allclose(
        actual, -np.asarray(expected), atol=1e-12
    )
