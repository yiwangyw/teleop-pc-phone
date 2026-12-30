from __future__ import annotations

import asyncio
import hmac
import logging
import math
import ssl
import time
from contextlib import suppress
from typing import Any

from .control_dispatcher import ControlDispatcher
from .protocol import (
    PROTOCOL_VERSION,
    ProtocolError,
    encode_message,
    parse_event,
    parse_hello,
    parse_object,
)
from .settings import AndroidTeleopSettings, read_secret


class AndroidWebSocketGateway:
    """Single-operator, TLS-only WebSocket presentation adapter."""

    def __init__(self, composition: Any, settings: AndroidTeleopSettings) -> None:
        self.composition = composition
        self.settings = settings
        self._auth_token = read_secret(settings.server.auth_token_file)
        self._active_lock = asyncio.Lock()
        self._logger = logging.getLogger(__name__)

    async def serve(self, stop_event: asyncio.Event) -> None:
        try:
            from websockets.asyncio.server import serve
        except ModuleNotFoundError as exc:
            raise RuntimeError(
                "websockets 15 is required in teleop_fps_py312; install the package dependencies"
            ) from exc
        ssl_context = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
        ssl_context.minimum_version = ssl.TLSVersion.TLSv1_2
        ssl_context.load_cert_chain(
            str(self.settings.server.certificate_file),
            str(self.settings.server.private_key_file),
        )
        async with serve(
            self._handle_connection,
            self.settings.server.bind_host,
            self.settings.server.port,
            ssl=ssl_context,
            max_size=self.settings.server.max_message_bytes,
            compression=None,
            ping_interval=None,
            close_timeout=1.0,
        ):
            self._logger.info(
                "Android control gateway listening on wss://%s:%d",
                self.settings.server.bind_host,
                self.settings.server.port,
            )
            await stop_event.wait()

    async def _handle_connection(self, websocket: Any) -> None:
        if self._active_lock.locked():
            await websocket.close(code=1013, reason="another operator is connected")
            return
        async with self._active_lock:
            dispatcher = ControlDispatcher(self.composition, self.settings)
            tasks: list[asyncio.Task[Any]] = []
            try:
                raw_hello = await asyncio.wait_for(websocket.recv(), timeout=5.0)
                hello = parse_hello(parse_object(raw_hello))
                self._validate_hello(hello)
                dispatcher.last_event_id = hello["event_id"]
                dispatcher.last_activity = time.monotonic()
                await websocket.send(
                    encode_message(
                        "hello_ack",
                        event_id=hello["event_id"],
                        base_frame=self.composition.config.robot.base_frame,
                        tool_frame=self.composition.config.robot.tool_frame,
                        target_topic=self.composition.config.cartesian.input_target_topic,
                        physical_camera_id=self.settings.camera.physical_camera_id,
                        width=self.settings.camera.width,
                        height=self.settings.camera.height,
                        display_rotation_degrees_cw=self.settings.camera.display_rotation_degrees_cw,
                        preview_mirrored=False,
                        view_quaternion_xyzw=self.composition.view_quaternion,
                        roll_axis=list(self.settings.control.roll_axis),
                    )
                )
                tasks = [
                    asyncio.create_task(self._sample_loop(dispatcher)),
                    asyncio.create_task(self._depth_loop(dispatcher)),
                    asyncio.create_task(self._rotation_loop(dispatcher)),
                    asyncio.create_task(self._feedback_loop(websocket)),
                    asyncio.create_task(self._watchdog_loop(websocket, dispatcher)),
                ]
                async for raw in websocket:
                    try:
                        event = _parse_negotiated_event(raw)
                        result = dispatcher.dispatch(event)
                        await websocket.send(
                            encode_message(
                                "ack",
                                event_id=event.event_id,
                                accepted=True if result is None else result.accepted,
                                status="ok" if result is None else result.status,
                                message="" if result is None else result.message,
                            )
                        )
                    except ProtocolError as exc:
                        await websocket.send(
                            encode_message("error", code=exc.code, message=str(exc))
                        )
            except ProtocolError as exc:
                with suppress(Exception):
                    await websocket.send(
                        encode_message("error", code=exc.code, message=str(exc))
                    )
                with suppress(Exception):
                    await websocket.close(code=1008, reason=exc.code)
            except asyncio.TimeoutError:
                with suppress(Exception):
                    await websocket.close(code=1008, reason="hello timeout")
            except Exception as exc:
                self._logger.warning("Android operator connection ended: %s", exc)
            finally:
                for task in tasks:
                    task.cancel()
                if tasks:
                    await asyncio.gather(*tasks, return_exceptions=True)
                dispatcher.disarm()

    def _validate_hello(self, hello: dict[str, Any]) -> None:
        camera = self.settings.camera
        if not hmac.compare_digest(
            hello["token"].encode("utf-8"), self._auth_token.encode("utf-8")
        ):
            raise ProtocolError("authentication_failed", "invalid operator token")
        if hello["physical_camera_id"] != camera.physical_camera_id:
            raise ProtocolError("camera_mismatch", "physical camera ID is not calibrated")
        if (hello["width"], hello["height"]) != (camera.width, camera.height):
            raise ProtocolError(
                "camera_mismatch",
                f"camera stream must be {camera.width}x{camera.height}",
            )
        if hello["preview_mirrored"]:
            raise ProtocolError("camera_mismatch", "mirrored previews are not supported by the fixed view")
        if hello["display_rotation_degrees_cw"] != camera.display_rotation_degrees_cw:
            raise ProtocolError("camera_mismatch", "display rotation does not match the configured fixed view")

    async def _sample_loop(self, dispatcher: ControlDispatcher) -> None:
        period = 1.0 / self.composition.config.cartesian.input_sample_hz
        while True:
            dispatcher.publish_tick()
            await asyncio.sleep(period)

    async def _depth_loop(self, dispatcher: ControlDispatcher) -> None:
        while True:
            dispatcher.depth_tick()
            await asyncio.sleep(0.02)

    async def _rotation_loop(self, dispatcher: ControlDispatcher) -> None:
        period = 1.0 / self.composition.config.control.rotation_update_hz
        while True:
            dispatcher.rotation_tick()
            await asyncio.sleep(period)

    async def _feedback_loop(self, websocket: Any) -> None:
        period = 1.0 / self.settings.server.feedback_hz
        while True:
            await websocket.send(self._feedback_message())
            await asyncio.sleep(period)

    async def _watchdog_loop(self, websocket: Any, dispatcher: ControlDispatcher) -> None:
        timeout = self.settings.server.heartbeat_timeout_s
        while True:
            await asyncio.sleep(min(0.1, timeout / 2.0))
            if time.monotonic() - dispatcher.last_activity > timeout:
                dispatcher.disarm()
                await websocket.close(code=1008, reason="heartbeat timeout")
                return

    def _feedback_message(self) -> str:
        snapshot = self.composition.system_store.snapshot()
        robot = snapshot.robot_state
        result = snapshot.command_result
        return encode_message(
            "state",
            connected=False if robot is None else robot.connected,
            robot_enabled=False if robot is None else robot.enabled,
            moving=False if robot is None else robot.moving,
            teleop_enabled=snapshot.teleop_enabled,
            mode=snapshot.interaction_mode,
            joint_update_hz=round(snapshot.joint_update_rate_hz, 1),
            actual_pose=_pose_value(snapshot.actual_pose),
            target_pose=_pose_value(snapshot.target_pose),
            actual_tcp_pixel=self._tcp_pixel_value(snapshot.actual_pose),
            target_tcp_pixel=self._tcp_pixel_value(snapshot.target_pose),
            command=None
            if result is None
            else {
                "accepted": result.accepted,
                "status": result.status,
                "message": result.message,
            },
        )

    def _tcp_pixel_value(self, pose: Any) -> dict[str, float] | None:
        if pose is None:
            return None
        try:
            u, v = self.composition.mapping.base_point_to_pixel(
                "front", (pose.x, pose.y, pose.z)
            )
        except (ValueError, RuntimeError):
            return None
        camera = self.settings.camera
        if not (math.isfinite(u) and math.isfinite(v)):
            return None
        if not (0.0 <= u < camera.width and 0.0 <= v < camera.height):
            return None
        return {"u": round(u, 2), "v": round(v, 2)}


def _pose_value(pose: Any) -> dict[str, Any] | None:
    if pose is None:
        return None
    return {
        "frame_id": pose.frame_id,
        "position": [pose.x, pose.y, pose.z],
        "orientation_xyzw": [pose.qx, pose.qy, pose.qz, pose.qw],
    }


def _parse_negotiated_event(raw: str | bytes) -> Any:
    """Validate v2 on every event; never overwrite a client's protocol version."""
    return parse_event(parse_object(raw))
