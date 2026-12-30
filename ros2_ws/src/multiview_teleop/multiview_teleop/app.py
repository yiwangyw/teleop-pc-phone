from __future__ import annotations

import argparse
import logging
import signal
import sys
from pathlib import Path


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Production multi-view ROS 2 robot teleoperation GUI"
    )
    parser.add_argument(
        "--config",
        nargs="?",
        const="",
        default="",
        help="application YAML; defaults to the package's installed profile selector",
    )
    parser.add_argument(
        "--cartesian-config",
        nargs="?",
        const="",
        default="",
        help="Cartesian teleoperation YAML; defaults to the application profile setting",
    )
    return parser


def _default_config_path() -> Path:
    try:
        from ament_index_python.packages import get_package_share_directory

        return (
            Path(get_package_share_directory("multiview_teleop"))
            / "config"
            / "application.yaml"
        )
    except (ModuleNotFoundError, LookupError):
        return Path(__file__).resolve().parents[1] / "config" / "application.yaml"


def main(argv: list[str] | None = None) -> int:
    command_line = list(sys.argv if argv is None else ["multiview_teleop", *argv])
    try:
        from rclpy.utilities import remove_ros_args

        application_arguments = remove_ros_args(args=command_line)[1:]
    except ModuleNotFoundError:
        application_arguments = command_line[1:]
    args = build_parser().parse_args(application_arguments)
    logging.basicConfig(
        level=logging.INFO,
        format="%(asctime)s %(levelname)s %(name)s: %(message)s",
    )
    config_path = Path(args.config).expanduser() if args.config else _default_config_path()

    try:
        from PyQt6.QtCore import QTimer
        from PyQt6.QtWidgets import QApplication

        from .bootstrap import compose_application
        from .presentation.qt import MainWindow
    except ModuleNotFoundError as exc:
        logging.getLogger(__name__).error(
            "required production dependency is missing: %s", exc.name
        )
        return 2

    composition = None
    window = None
    try:
        composition = compose_application(
            config_path,
            Path(args.cartesian_config).expanduser() if args.cartesian_config else None,
        )
        application = QApplication(sys.argv[:1])
        application.setApplicationName("Multi-View Robot Teleoperation")
        composition.backend.state_port.start()
        window = MainWindow(
            composition.config,
            composition.session,
            composition.input_controller,
            composition.system_store,
            composition.camera_sources,
            composition.backend.spin,
            composition.shutdown_adapters,
        )
        signal.signal(signal.SIGINT, lambda _signal, _frame: window.close())
        signal.signal(signal.SIGTERM, lambda _signal, _frame: window.close())
        signal_timer = QTimer()
        signal_timer.setInterval(250)
        signal_timer.timeout.connect(lambda: None)
        signal_timer.start()
        window.show()
        return int(application.exec())
    except Exception:
        logging.getLogger(__name__).exception("multiview teleoperation startup failed")
        return 1
    finally:
        if window is not None and window.isVisible():
            window.close()
        elif composition is not None:
            try:
                composition.shutdown_adapters()
            except Exception:
                logging.getLogger(__name__).exception("final adapter shutdown failed")


if __name__ == "__main__":
    raise SystemExit(main())
