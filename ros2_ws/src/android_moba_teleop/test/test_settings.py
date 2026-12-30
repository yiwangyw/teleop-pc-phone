from pathlib import Path

import pytest

from android_moba_teleop.settings import (
    load_settings,
    read_secret,
    use_calibrated_image_size,
)


def test_phone_calibration_uses_latest_common_tf_sampling() -> None:
    launch_file = Path(__file__).parents[1] / "launch/android_phone_calibration.launch.py"
    source = launch_file.read_text(encoding="utf-8")

    assert '"sampling_sync_mode": "latest_common"' in source
    assert '"sampling_max_age_s": 1.0' in source


def test_settings_paths_are_resolved_relative_to_source(tmp_path: Path) -> None:
    config = tmp_path / "config.yaml"
    config.write_text(
        """
multiview_application_file: multiview.yaml
server:
  bind_host: 127.0.0.1
  port: 8765
  certificate_file: tls/server.crt
  private_key_file: tls/server.key
  auth_token_file: tls/token
  heartbeat_timeout_s: 0.5
  max_message_bytes: 65536
  feedback_hz: 10
phone_camera:
  physical_camera_id: rear
  width: 1920
  height: 1080
  optical_frame: phone_optical
  intrinsics_file: calibration/intrinsics.yaml
  handeye_calibration_file: calibration/handeye.calib
control:
  depth_speed_m_s: 0.05
""",
        encoding="utf-8",
    )
    settings = load_settings(config)
    assert settings.server.certificate_file == (tmp_path / "tls/server.crt").resolve()
    assert settings.camera.intrinsics_file == (
        tmp_path / "calibration/intrinsics.yaml"
    ).resolve()


def test_short_operator_secret_is_rejected(tmp_path: Path) -> None:
    secret = tmp_path / "token"
    secret.write_text("too-short", encoding="utf-8")
    with pytest.raises(ValueError, match="at least 32"):
        read_secret(secret)


def test_runtime_image_size_comes_from_intrinsics(tmp_path: Path) -> None:
    cv2 = pytest.importorskip("cv2")
    config = tmp_path / "config.yaml"
    config.write_text(
        """
multiview_application_file: multiview.yaml
server:
  bind_host: 127.0.0.1
  port: 8765
  certificate_file: tls/server.crt
  private_key_file: tls/server.key
  auth_token_file: tls/token
  heartbeat_timeout_s: 0.5
  max_message_bytes: 65536
  feedback_hz: 10
phone_camera:
  physical_camera_id: rear
  width: 1920
  height: 1080
  optical_frame: phone_optical
  intrinsics_file: calibration/intrinsics.yaml
  handeye_calibration_file: calibration/handeye.calib
control:
  depth_speed_m_s: 0.05
""",
        encoding="utf-8",
    )
    intrinsics = tmp_path / "calibration/intrinsics.yaml"
    intrinsics.parent.mkdir()
    storage = cv2.FileStorage(str(intrinsics), cv2.FILE_STORAGE_WRITE)
    storage.write("image_width", 1280)
    storage.write("image_height", 720)
    storage.release()

    settings = use_calibrated_image_size(load_settings(config))

    assert (settings.camera.width, settings.camera.height) == (1280, 720)


def test_tracker_and_gateway_share_project_files(monkeypatch, tmp_path):
    import yaml
    from ezgripper_description.paths import project_path

    monkeypatch.setenv("TELEOP_ROOT", str(tmp_path))
    config = Path(__file__).parents[1] / "config"
    settings = load_settings(config / "android_moba_teleop.yaml")
    document = yaml.safe_load((config / "phone_calibration.yaml").read_text())
    tracker = document["phone_apriltag_tracker"]["ros__parameters"]
    for field in ("auth_token_file", "private_key_file", "certificate_file"):
        value = getattr(settings.server, field)
        assert value == project_path(tracker[field])
        assert value.parent == tmp_path / ".secrets/android_moba_teleop"
    assert project_path(tracker["intrinsics_file"]) == settings.camera.intrinsics_file
    assert settings.camera.intrinsics_file.parent == tmp_path / "calibration/android_phone"
    assert settings.camera.physical_camera_id == tracker["physical_camera_id"]
    assert settings.camera.optical_frame == tracker["camera_frame"]
