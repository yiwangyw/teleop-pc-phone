from __future__ import annotations

import json
import math
from dataclasses import dataclass
from typing import Any


PROTOCOL_VERSION = 2


class ProtocolError(ValueError):
    def __init__(self, code: str, message: str) -> None:
        super().__init__(message)
        self.code = code


@dataclass(frozen=True, slots=True)
class ClientEvent:
    event_id: int
    event_type: str
    payload: dict[str, Any]


def parse_object(raw: str | bytes) -> dict[str, Any]:
    if isinstance(raw, bytes):
        raise ProtocolError("binary_not_allowed", "control messages must be UTF-8 JSON")
    try:
        value = json.loads(raw)
    except (json.JSONDecodeError, UnicodeError) as exc:
        raise ProtocolError("invalid_json", "message is not valid JSON") from exc
    if not isinstance(value, dict):
        raise ProtocolError("invalid_message", "message must be a JSON object")
    return value


def parse_hello(value: dict[str, Any]) -> dict[str, Any]:
    if value.get("v") != PROTOCOL_VERSION or value.get("type") != "hello":
        raise ProtocolError("version_mismatch", "a protocol v2 hello is required; update the Android app and gateway together")
    rotation = _integer(value, "display_rotation_degrees_cw", minimum=0)
    if rotation not in (0, 90, 180, 270):
        raise ProtocolError("invalid_input", "display rotation must be a quarter turn")
    return {
        "event_id": _event_id(value),
        "token": _string(value, "token"),
        "physical_camera_id": _string(value, "physical_camera_id"),
        "width": _integer(value, "width", minimum=1),
        "height": _integer(value, "height", minimum=1),
        "display_rotation_degrees_cw": rotation,
        "preview_mirrored": _boolean(value, "preview_mirrored"),
    }


def parse_event(value: dict[str, Any]) -> ClientEvent:
    if value.get("v") != PROTOCOL_VERSION:
        raise ProtocolError("version_mismatch", "protocol version must be 2")
    event_type = _string(value, "type")
    event_id = _event_id(value)
    payload: dict[str, Any] = {}
    if event_type == "enable":
        payload["enabled"] = _boolean(value, "enabled")
    elif event_type in {"drag_begin", "drag_move"}:
        payload.update(
            u=_finite_number(value, "pixel_u"),
            v=_finite_number(value, "pixel_v"),
            width=_integer(value, "width", minimum=1),
            height=_integer(value, "height", minimum=1),
        )
    elif event_type == "depth":
        payload["value"] = _bounded_number(value, "value", -1.0, 1.0)
    elif event_type in {"orientation_button_down", "orientation_button_up"}:
        action = _string(value, "action")
        if action not in {"pitch_up", "pitch_down", "yaw_left", "yaw_right"}:
            raise ProtocolError("invalid_input", "invalid orientation button")
        payload["action"] = action
    elif event_type == "roll_delta":
        payload["delta_angle_rad"] = _bounded_number(value, "delta_angle_rad", -math.pi, math.pi)
    elif event_type == "roll_end":
        payload["cancelled"] = _boolean(value, "cancelled") if "cancelled" in value else False
    elif event_type == "speed_scale":
        payload["scale"] = _bounded_number(value, "scale", 0.05, 1.0)
    elif event_type not in {
        "drag_end",
        "hold",
        "gripper_open",
        "gripper_close",
        "heartbeat",
        "roll_begin",
    }:
        raise ProtocolError("unknown_event", f"unsupported event type {event_type!r}")
    return ClientEvent(event_id, event_type, payload)


def encode_message(message_type: str, **values: Any) -> str:
    return json.dumps(
        {"v": PROTOCOL_VERSION, "type": message_type, **values},
        separators=(",", ":"),
        allow_nan=False,
    )


def _event_id(value: dict[str, Any]) -> int:
    result = _integer(value, "event_id", minimum=0)
    if result > 9_007_199_254_740_991:
        raise ProtocolError("invalid_event_id", "event_id exceeds the JSON exact integer range")
    return result


def _string(value: dict[str, Any], key: str) -> str:
    result = value.get(key)
    if not isinstance(result, str) or not result.strip():
        raise ProtocolError("invalid_input", f"{key} must be a non-empty string")
    return result.strip()


def _boolean(value: dict[str, Any], key: str) -> bool:
    result = value.get(key)
    if not isinstance(result, bool):
        raise ProtocolError("invalid_input", f"{key} must be boolean")
    return result


def _integer(value: dict[str, Any], key: str, *, minimum: int) -> int:
    result = value.get(key)
    if isinstance(result, bool) or not isinstance(result, int) or result < minimum:
        raise ProtocolError("invalid_input", f"{key} must be an integer >= {minimum}")
    return result


def _finite_number(value: dict[str, Any], key: str) -> float:
    result = value.get(key)
    if isinstance(result, bool) or not isinstance(result, (int, float)):
        raise ProtocolError("invalid_input", f"{key} must be a number")
    result = float(result)
    if not math.isfinite(result):
        raise ProtocolError("invalid_input", f"{key} must be finite")
    return result


def _bounded_number(value: dict[str, Any], key: str, lower: float, upper: float) -> float:
    result = _finite_number(value, key)
    if not lower <= result <= upper:
        raise ProtocolError("invalid_input", f"{key} must be in [{lower}, {upper}]")
    return result
