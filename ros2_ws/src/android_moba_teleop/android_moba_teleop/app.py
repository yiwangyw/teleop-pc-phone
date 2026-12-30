from __future__ import annotations

import argparse
import asyncio
import logging
import signal
import sys
from pathlib import Path

from .composition import compose_android_teleop
from .settings import load_settings, require_runtime_files, use_calibrated_image_size
from .websocket_gateway import AndroidWebSocketGateway


def _default_config_path() -> Path:
    try:
        from ament_index_python.packages import get_package_share_directory

        return (
            Path(get_package_share_directory("android_moba_teleop"))
            / "config"
            / "android_moba_teleop.yaml"
        )
    except (ModuleNotFoundError, LookupError):
        return Path(__file__).resolve().parents[1] / "config" / "android_moba_teleop.yaml"


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Native Android gateway for the real UR3e Cartesian teleop backend"
    )
    parser.add_argument("--config", type=Path, default=_default_config_path())
    return parser


async def _run(config_path: Path) -> None:
    settings = load_settings(config_path)
    require_runtime_files(settings)
    settings = use_calibrated_image_size(settings)
    composition = compose_android_teleop(settings)
    gateway = AndroidWebSocketGateway(composition, settings)
    stop_event = asyncio.Event()
    loop = asyncio.get_running_loop()
    for signum in (signal.SIGINT, signal.SIGTERM):
        loop.add_signal_handler(signum, stop_event.set)
    try:
        composition.start()
        await _apply_initial_speed_scale(composition)
        await gateway.serve(stop_event)
    finally:
        composition.shutdown()


async def _apply_initial_speed_scale(composition) -> None:
    result = None
    for _attempt in range(30):
        result = composition.session.set_speed_scale(
            composition.config.control.velocity_scale
        )
        if result.accepted:
            return
        await asyncio.sleep(0.1)
    logging.getLogger(__name__).warning(
        "initial UR speed scale was not applied: %s",
        "unknown failure" if result is None else result.message,
    )


def main(argv: list[str] | None = None) -> int:
    command_line = list(sys.argv if argv is None else ["android_moba_teleop", *argv])
    try:
        from rclpy.utilities import remove_ros_args

        arguments = remove_ros_args(args=command_line)[1:]
    except ModuleNotFoundError:
        arguments = command_line[1:]
    args = build_parser().parse_args(arguments)
    logging.basicConfig(
        level=logging.INFO,
        format="%(asctime)s %(levelname)s %(name)s: %(message)s",
    )
    try:
        asyncio.run(_run(args.config.expanduser()))
    except KeyboardInterrupt:
        return 0
    except Exception:
        logging.getLogger(__name__).exception("Android MOBA teleop startup failed")
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
