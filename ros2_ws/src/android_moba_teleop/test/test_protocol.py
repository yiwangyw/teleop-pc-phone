import json

import pytest

from android_moba_teleop.protocol import ProtocolError, parse_event, parse_hello, parse_object
from android_moba_teleop.websocket_gateway import _parse_negotiated_event


def test_control_hello_carries_calibrated_camera_identity() -> None:
    value = parse_hello(
        parse_object(
            json.dumps(
                {
                    "v": 2,
                    "type": "hello",
                    "event_id": 4,
                    "token": "a" * 64,
                    "physical_camera_id": "rear-wide-0",
                    "width": 1920,
                    "height": 1080,
                    "display_rotation_degrees_cw": 0,
                    "preview_mirrored": False,
                }
            )
        )
    )
    assert value["physical_camera_id"] == "rear-wide-0"
    assert (value["width"], value["height"]) == (1920, 1080)


@pytest.mark.parametrize(
    "message",
    [
        {"v": 2, "type": "depth", "event_id": 1, "value": float("nan")},
        {"v": 2, "type": "depth", "event_id": 1, "value": 1.01},
        {"v": 2, "type": "orientation_button_down", "event_id": 1, "action": "roll"},
        {"v": 2, "type": "roll_delta", "event_id": 1, "delta_angle_rad": float("inf")},
        {"v": 2, "type": "roll_delta", "event_id": 1, "delta_angle_rad": 3.15},
        {"v": 2, "type": "roll_delta", "event_id": 1, "delta_angle_rad": True},
        {"v": 2, "type": "roll_end", "event_id": 1, "cancelled": 1},
        {
            "v": 2,
            "type": "drag_move",
            "event_id": 1,
            "pixel_u": 1,
            "pixel_v": 1,
            "width": 0,
            "height": 2,
        },
    ],
)
def test_invalid_or_nonfinite_motion_input_is_rejected(message) -> None:
    with pytest.raises(ProtocolError):
        parse_event(message)


def test_binary_control_payload_is_rejected() -> None:
    with pytest.raises(ProtocolError, match="UTF-8 JSON"):
        parse_object(b"{}")


@pytest.mark.parametrize("legacy_pixel_v", [0.0, 1.0, 240.0, 725.5])
def test_v2_does_not_rewrite_legacy_or_invalid_protocol_fields(legacy_pixel_v) -> None:
    message = {
        "type": "drag_move",
        "event_id": 8,
        "u": 320.0,
        # The old client overwrote protocol v=1 with this vertical coordinate.
        "v": legacy_pixel_v,
        "width": 1920,
        "height": 1440,
    }

    with pytest.raises(ProtocolError):
        _parse_negotiated_event(json.dumps(message))


def test_drag_has_distinct_protocol_and_pixel_v_fields() -> None:
    event = parse_event(
        {
            "v": 2,
            "type": "drag_begin",
            "event_id": 3,
            "pixel_u": 100.0,
            "pixel_v": 725.5,
            "width": 1920,
            "height": 1440,
        }
    )

    assert event.payload["u"] == 100.0
    assert event.payload["v"] == 725.5


@pytest.mark.parametrize("event_type", ["roll_begin", "roll_end", "hold", "heartbeat"])
def test_v2_orientation_lifecycle_events(event_type):
    assert parse_event({"v": 2, "type": event_type, "event_id": 1}).event_type == event_type


def test_v1_hello_is_rejected_before_camera_metadata():
    with pytest.raises(ProtocolError, match="v2"):
        parse_hello({"v": 1, "type": "hello"})


@pytest.mark.parametrize("action", ["pitch_up", "pitch_down", "yaw_left", "yaw_right"])
def test_v2_outer_button_actions(action):
    for event_type in ("orientation_button_down", "orientation_button_up"):
        event = parse_event({"v": 2, "type": event_type, "event_id": 1, "action": action})
        assert event.payload == {"action": action}
