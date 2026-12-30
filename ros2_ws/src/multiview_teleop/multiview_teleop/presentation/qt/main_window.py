from __future__ import annotations

import logging
from functools import partial
from typing import Any

from PyQt6.QtCore import QTimer, Qt
from PyQt6.QtGui import QCloseEvent, QKeyEvent, QShowEvent
from PyQt6.QtWidgets import QHBoxLayout, QMainWindow, QMessageBox, QVBoxLayout, QWidget

from ...application.input_controller import InputController
from ...application.system_state_store import SystemStateStore
from ...application.teleop_session import TeleopSession
from ...ports.camera_source_port import CameraSourcePort
from .theme import DARK_STYLESHEET
from .widgets import CameraWorkspace, ControlGuide, HeaderBar, JointPlot, TeleopStatusBar
from .workers import CameraWorker, RosExecutorWorker


class MainWindow(QMainWindow):
    def __init__(
        self,
        config: Any,
        session: TeleopSession,
        input_controller: InputController,
        system_store: SystemStateStore,
        camera_sources: dict[str, CameraSourcePort],
        ros_spin: Any,
        shutdown_adapters: Any,
    ) -> None:
        super().__init__()
        self.setWindowTitle("Multi-View Robot Teleoperation")
        self.setMinimumSize(config.ui.minimum_width, config.ui.minimum_height)
        self.setStyleSheet(DARK_STYLESHEET)
        self._config = config
        self._session = session
        self._input = input_controller
        self._system_store = system_store
        self._shutdown_adapters = shutdown_adapters
        self._closing = False
        self._workers_started = False
        self._logger = logging.getLogger(__name__)

        central = QWidget()
        layout = QVBoxLayout(central)
        layout.setContentsMargins(7, 7, 7, 7)
        layout.setSpacing(6)
        self._header = HeaderBar(
            config.robot,
            config.cameras,
            initial_velocity_scale=config.control.velocity_scale,
        )
        self._workspace = CameraWorkspace(config.cameras)
        self._control_guide = ControlGuide(
            config.keys, rotation_frame=config.control.rotation_frame
        )
        self._joint_plot = JointPlot(
            config.robot.joints, config.ui.joint_history_seconds
        )
        self._status = TeleopStatusBar(config.cameras)
        layout.addWidget(self._header, 0)
        body = QHBoxLayout()
        body.setSpacing(6)
        body.addWidget(self._control_guide, 0)
        views = QVBoxLayout()
        views.setSpacing(6)
        views.addWidget(self._workspace, 1)
        views.addWidget(self._joint_plot, 0)
        body.addLayout(views, 1)
        layout.addLayout(body, 1)
        layout.addWidget(self._status, 0)
        self.setCentralWidget(central)

        self._camera_workers = {
            camera_id: CameraWorker(source)
            for camera_id, source in camera_sources.items()
        }
        self._ros_worker = RosExecutorWorker(ros_spin)
        self._ros_worker.failed.connect(self._on_ros_failure)
        for worker in self._camera_workers.values():
            worker.status_changed.connect(self._on_camera_status)

        for role in ("front", "side"):
            panel = self._workspace.panels[role]
            for signal, callback in (
                (panel.pixel_moved, self._input.pointer_moved),
                (panel.drag_started, self._input.begin_drag),
                (panel.drag_moved, self._on_main_dragged),
                (panel.drag_ended, self._input.end_drag),
                (panel.wheel_steps, self._input.wheel),
                (panel.input_key_pressed, self._input.key_pressed),
                (panel.input_key_released, self._input.key_released),
                (panel.focus_changed, self._input.set_main_focus),
            ):
                signal.connect(partial(self._route_main_input, role, callback))

        self._header.main_view_switch_clicked.connect(self._switch_main_view)
        self._header.teleop_toggled.connect(self._on_teleop_toggled)
        self._header.hold_clicked.connect(self._session.hold)
        self._header.clear_clicked.connect(self._session.clear_pending_commands)
        self._header.speed_scale_changed.connect(self._on_speed_scale_changed)

        self._render_timer = QTimer(self)
        self._render_timer.setInterval(max(1, round(1000.0 / config.ui.camera_render_hz)))
        self._render_timer.timeout.connect(self._render_latest_frames)
        self._state_timer = QTimer(self)
        self._state_timer.setInterval(
            max(1, round(1000.0 / config.ui.joint_plot_update_hz))
        )
        self._state_timer.timeout.connect(self._refresh_state)
        self._rotation_timer = QTimer(self)
        self._rotation_timer.setInterval(
            max(1, round(1000.0 / config.control.rotation_update_hz))
        )
        self._rotation_timer.timeout.connect(self._input.rotation_tick)
        self._input_sample_timer = QTimer(self)
        self._input_sample_timer.setInterval(
            max(1, round(1000.0 / config.cartesian.input_sample_hz))
        )
        self._input_sample_timer.timeout.connect(self._session.publish_target_sample)
        self._initial_velocity_timer = QTimer(self)
        self._initial_velocity_timer.setInterval(500)
        self._initial_velocity_timer.timeout.connect(
            self._apply_initial_velocity_scale
        )

    def showEvent(self, event: QShowEvent) -> None:
        super().showEvent(event)
        if self._workers_started:
            return
        self._workers_started = True
        self._ros_worker.start()
        self._apply_initial_velocity_scale()
        for worker in self._camera_workers.values():
            worker.start()
        self._render_timer.start()
        self._state_timer.start()
        self._rotation_timer.start()
        self._input_sample_timer.start()

    def keyPressEvent(self, event: QKeyEvent) -> None:
        if event.key() == Qt.Key.Key_Escape:
            self._workspace.restore_layout()
            event.accept()
            return
        super().keyPressEvent(event)

    def closeEvent(self, event: QCloseEvent) -> None:
        if self._closing:
            event.accept()
            return
        self._closing = True
        self._render_timer.stop()
        self._state_timer.stop()
        self._rotation_timer.stop()
        self._input_sample_timer.stop()
        self._initial_velocity_timer.stop()
        self._input.stop()
        try:
            self._session.stop_accepting_input()
        except Exception:
            self._logger.exception("failed to disable teleoperation during shutdown")
        for worker in self._camera_workers.values():
            worker.stop()
        for worker in self._camera_workers.values():
            if not worker.wait(4000):
                self._logger.error("camera worker %s did not stop", worker.objectName())
        self._ros_worker.stop()
        if not self._ros_worker.wait(4000):
            self._logger.error("ROS executor worker did not stop")
        try:
            self._shutdown_adapters()
        except Exception:
            self._logger.exception("adapter shutdown failed")
        event.accept()

    def _on_teleop_toggled(self, enabled: bool) -> None:
        result = self._session.set_enabled(enabled)
        if enabled and not result.accepted:
            self._header.force_teleop_state(False)

    def _apply_initial_velocity_scale(self) -> None:
        result = self._session.set_speed_scale(self._config.control.velocity_scale)
        if result.accepted or result.status != "speed_scale_unavailable":
            self._initial_velocity_timer.stop()
        elif not self._initial_velocity_timer.isActive():
            self._initial_velocity_timer.start()

    def _on_speed_scale_changed(self, scale: float) -> None:
        self._initial_velocity_timer.stop()
        self._session.set_speed_scale(scale)

    def _on_camera_status(
        self, camera_id: str, connected: bool, fps: float, message: str
    ) -> None:
        self._system_store.update_camera_status(camera_id, connected, fps, message)
        panel = next(
            (
                item
                for item in self._workspace.panels.values()
                if item.descriptor.camera_id == camera_id
            ),
            None,
        )
        if panel is not None:
            panel.set_camera_status(connected, fps, message)

    def _route_main_input(self, role: str, callback: Any, *args: Any) -> None:
        if role == self._workspace.main_role:
            callback(*args)

    def _switch_main_view(self) -> None:
        role = "side" if self._workspace.main_role == "front" else "front"
        panel = self._workspace.panels[role]
        result = self._input.select_main_camera(panel.descriptor.camera_id)
        if not result.accepted:
            QMessageBox.warning(self, "Main view unchanged", result.message)
            return
        self._workspace.set_main_role(role)
        self._control_guide.set_main_view(role)
        self._header.set_main_view(role)
        self._status.set_main_view(role)
        panel.setFocus(Qt.FocusReason.OtherFocusReason)
        self._input.set_main_focus(panel.hasFocus())
        self._refresh_state()

    def _on_main_dragged(
        self, u: float, v: float, frame_width: int, frame_height: int
    ) -> None:
        result = self._input.drag_to(u, v, frame_width, frame_height)
        if result is not None:
            self._workspace.main_panel.set_target_marker(
                u, v, valid=result.accepted
            )

    def _render_latest_frames(self) -> None:
        panels_by_id = {
            panel.descriptor.camera_id: panel
            for panel in self._workspace.panels.values()
        }
        for camera_id, worker in self._camera_workers.items():
            item = worker.take_latest_frame()
            if item is not None:
                rgb_frame, _timestamp, _sequence = item
                panels_by_id[camera_id].set_frame(rgb_frame)

    def _refresh_state(self) -> None:
        snapshot = self._system_store.snapshot()
        self._header.update_snapshot(snapshot)
        self._joint_plot.update_sample(snapshot.joint_sample)
        self._status.update_snapshot(snapshot)

    def _on_ros_failure(self, message: str) -> None:
        self._logger.error("ROS executor failed: %s", message)
        if not self._closing:
            QMessageBox.critical(self, "ROS 2 executor stopped", message)
            self.close()
