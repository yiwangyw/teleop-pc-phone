"""Check phone-specific composition without starting ROS or connecting hardware."""

from pathlib import Path
from unittest.mock import Mock

from android_moba_teleop import composition
from android_moba_teleop.settings import load_settings
from multiview_teleop.bootstrap.config_loader import load_configuration


def test_phone_omits_cartesian_box_from_session_and_backend(monkeypatch):
    package = Path(__file__).resolve().parents[1]
    settings = load_settings(package / "config/android_moba_teleop.yaml")
    original = load_configuration(settings.multiview_application_file)
    mapping = Mock()
    mapping.camera_orientation_in_base.return_value = (0.0, 0.0, 0.0, 1.0)
    monkeypatch.setattr(composition, "load_configuration", lambda path: original)
    monkeypatch.setattr(
        composition.ExistingMappingAdapter, "from_files", lambda *args, **kwargs: mapping
    )

    phone = composition.compose_android_teleop(settings)

    assert original.robot.workspace is not None
    assert phone.config.robot.workspace is None
    assert phone.backend._runtime.descriptor is phone.config.robot
    assert phone.session._descriptor is phone.config.robot
    assert phone.config.robot_settings == original.robot_settings
    assert phone.config.robot.joints == original.robot.joints
    assert not phone.session.enabled
    assert not phone.backend._runtime._started
