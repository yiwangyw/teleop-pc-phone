import cv2
import numpy as np
import pytest

from teleop_fps_external_calibration.apriltag_tf_tracker import (
    create_detector_parameters,
    load_apriltag_dictionary,
    load_intrinsics,
    solve_tag_pose,
)
from teleop_fps_external_calibration.geometry import tag_object_points


@pytest.fixture
def intrinsics(tmp_path):
    path = tmp_path / "synthetic.yaml"
    store = cv2.FileStorage(str(path), cv2.FILE_STORAGE_WRITE)
    store.write("camera_matrix", np.array([[1500., 0., 960.], [0., 1500., 540.], [0., 0., 1.]]))
    store.write("distortion_coefficients", np.zeros((1, 5)))
    store.write("image_width", 1920)
    store.write("image_height", 1080)
    store.release()
    return path


def test_apriltag_dictionary_loads_with_installed_opencv():
    dictionary = load_apriltag_dictionary()

    assert dictionary is not None


def test_detector_parameters_are_mutable_with_installed_opencv():
    parameters = create_detector_parameters()

    assert parameters.cornerRefinementMethod == cv2.aruco.CORNER_REFINE_SUBPIX
    assert parameters.cornerRefinementWinSize == 5


def test_intrinsics_are_for_the_configured_camera_resolution(intrinsics):
    camera_matrix, distortion, size = load_intrinsics(intrinsics)

    assert size == (1920, 1080)
    assert camera_matrix.shape == (3, 3)
    assert distortion.size == 5


def test_missing_intrinsics_are_rejected(tmp_path):
    with pytest.raises(FileNotFoundError):
        load_intrinsics(tmp_path / "missing.yaml")


def test_solve_tag_pose_recovers_synthetic_80_mm_pose(intrinsics):
    camera_matrix, distortion, _ = load_intrinsics(intrinsics)
    expected_rotation = np.array([[0.2], [-0.1], [0.05]], dtype=np.float64)
    expected_translation = np.array([[0.03], [-0.02], [0.75]], dtype=np.float64)
    image_points, _ = cv2.projectPoints(
        tag_object_points(0.080),
        expected_rotation,
        expected_translation,
        camera_matrix,
        distortion,
    )

    _rotation, translation, rotation_matrix, error_px = solve_tag_pose(
        image_points.reshape(4, 2), camera_matrix, distortion, 0.080
    )

    assert error_px < 1e-6
    assert translation == pytest.approx(expected_translation.reshape(3), abs=1e-6)
    assert np.linalg.det(rotation_matrix) == pytest.approx(1.0, abs=1e-8)
