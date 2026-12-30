from __future__ import annotations

import numpy as np
import pytest

from multiview_teleop.adapters.mappings.existing_mapping_adapter import (
    ExistingMappingAdapter,
    MappingCalibration,
    _camera_matrix_for_capture_size,
)
from multiview_teleop.domain.errors import ConfigurationError, MappingError


def test_pixel_is_undistorted_to_normalized_image_coordinates() -> None:
    adapter = ExistingMappingAdapter(
        {
            "front": MappingCalibration(
                camera_id="front",
                width=640,
                height=480,
                camera_matrix=np.array(
                    [[400.0, 0.0, 320.0], [0.0, 400.0, 240.0], [0.0, 0.0, 1.0]]
                ),
                distortion=np.zeros((1, 5)),
                base_to_camera=np.array(
                    [
                        [1.0, 0.0, 0.0, 0.1],
                        [0.0, 1.0, 0.0, -0.2],
                        [0.0, 0.0, -1.0, 1.0],
                        [0.0, 0.0, 0.0, 1.0],
                    ]
                ),
            )
        }
    )

    x, y = adapter.pixel_to_normalized("front", 360.0, 200.0)

    assert x == pytest.approx(0.1)
    assert y == pytest.approx(-0.1)


def test_points_round_trip_between_camera_and_rotated_base_frame() -> None:
    camera_to_base = np.array(
        [
            [0.0, -1.0, 0.0, 0.4],
            [1.0, 0.0, 0.0, -0.2],
            [0.0, 0.0, 1.0, 0.1],
            [0.0, 0.0, 0.0, 1.0],
        ]
    )
    adapter = ExistingMappingAdapter(
        {
            "front": MappingCalibration(
                "front",
                640,
                480,
                np.eye(3),
                np.zeros((1, 5)),
                camera_to_base,
            )
        }
    )

    base = adapter.camera_point_to_base("front", (0.2, -0.1, 0.5))
    camera = adapter.base_point_to_camera("front", base)

    assert base == pytest.approx((0.5, 0.0, 0.6))
    assert camera == pytest.approx((0.2, -0.1, 0.5))


def test_base_point_projects_to_distorted_image_pixel() -> None:
    adapter = ExistingMappingAdapter(
        {
            "front": MappingCalibration(
                "front",
                640,
                480,
                np.array(
                    [[400.0, 0.0, 320.0], [0.0, 400.0, 240.0], [0.0, 0.0, 1.0]]
                ),
                np.zeros((1, 5)),
                np.eye(4),
            )
        }
    )

    pixel = adapter.base_point_to_pixel("front", (0.10, -0.05, 0.50))

    assert pixel == pytest.approx((400.0, 200.0))


def test_base_point_projection_rejects_point_behind_camera() -> None:
    adapter = ExistingMappingAdapter(
        {
            "front": MappingCalibration(
                "front", 640, 480, np.eye(3), np.zeros((1, 5)), np.eye(4)
            )
        }
    )

    with pytest.raises(MappingError, match="behind"):
        adapter.base_point_to_pixel("front", (0.0, 0.0, -0.1))


def test_mapping_rejects_pixels_outside_calibrated_frame() -> None:
    adapter = ExistingMappingAdapter(
        {
            "front": MappingCalibration(
                "front",
                10,
                10,
                np.eye(3),
                np.zeros((1, 5)),
                np.array(
                    [
                        [1.0, 0.0, 0.0, 0.0],
                        [0.0, 1.0, 0.0, 0.0],
                        [0.0, 0.0, -1.0, 1.0],
                        [0.0, 0.0, 0.0, 1.0],
                    ]
                ),
            )
        }
    )

    with pytest.raises(MappingError, match="outside"):
        adapter.pixel_to_normalized("front", 10.0, 2.0)


def test_camera_matrix_scales_for_equal_aspect_ratio_capture() -> None:
    original = np.array(
        [[1500.0, 0.0, 960.0], [0.0, 1503.0, 540.0], [0.0, 0.0, 1.0]]
    )

    scaled = _camera_matrix_for_capture_size(
        "top", original, (1920, 1080), (640, 360)
    )

    np.testing.assert_allclose(
        scaled,
        [[500.0, 0.0, 320.0], [0.0, 501.0, 180.0], [0.0, 0.0, 1.0]],
    )
    np.testing.assert_array_equal(
        original,
        [[1500.0, 0.0, 960.0], [0.0, 1503.0, 540.0], [0.0, 0.0, 1.0]],
    )


def test_camera_matrix_rejects_capture_with_different_aspect_ratio() -> None:
    with pytest.raises(ConfigurationError, match="aspect ratios must match"):
        _camera_matrix_for_capture_size(
            "top", np.eye(3), (1920, 1080), (640, 480)
        )
