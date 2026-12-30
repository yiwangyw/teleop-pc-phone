import math

import pytest

from ezgripper_ros2.settings import EZGripperSettings


def test_configured_native_range_and_si_conversions() -> None:
    settings = EZGripperSettings(
        open_position_percent=100.0,
        close_position_percent=0.0,
        default_effort_percent=50.0,
        max_width_m=0.145,
        rated_force_newtons=35.0,
    )

    assert settings.native_position_from_gap(0.0) == pytest.approx(0.0)
    assert settings.native_position_from_gap(0.145) == pytest.approx(100.0)
    assert settings.gap_from_native_position(50.0) == pytest.approx(0.0725)
    assert settings.effort_percent_from_newtons(0.0) == pytest.approx(50.0)
    assert settings.effort_percent_from_newtons(17.5) == pytest.approx(50.0)
    assert settings.newtons_from_effort_percent(50.0) == pytest.approx(17.5)


@pytest.mark.parametrize(
    ("field", "value"),
    [
        ("default_effort_percent", 101.0),
        ("motion_speed_percent_per_s", 0.0),
        ("motion_speed_percent_per_s", 0.5),
        ("motion_speed_percent_per_s", 101.0),
        ("motion_speed_percent_per_s", math.nan),
        ("motion_speed_percent_per_s", math.inf),
        ("open_position_percent", math.nan),
        ("close_position_percent", -1.0),
        ("max_width_m", 0.0),
        ("rated_force_newtons", -1.0),
    ],
)
def test_invalid_settings_are_rejected(field: str, value: float) -> None:
    with pytest.raises(ValueError):
        EZGripperSettings(**{field: value})


def test_out_of_range_standard_action_values_are_rejected() -> None:
    settings = EZGripperSettings()

    with pytest.raises(ValueError, match="gripper gap"):
        settings.native_position_from_gap(0.2)
    with pytest.raises(ValueError, match="rated"):
        settings.effort_percent_from_newtons(36.0)
