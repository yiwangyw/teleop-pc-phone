from __future__ import annotations

from PyQt6.QtCore import QSignalBlocker, Qt, pyqtSignal
from PyQt6.QtWidgets import (
    QCheckBox,
    QFrame,
    QGridLayout,
    QHBoxLayout,
    QLabel,
    QPushButton,
    QSlider,
    QVBoxLayout,
    QWidget,
)

from ....application.system_state_store import SystemSnapshot
from ....domain.camera import CameraDescriptor
from ....domain.robot import RobotDescriptor
from ..theme import CONNECTED_STYLE, DISCONNECTED_STYLE, WARNING_STYLE
from ..view_models import PoseViewModel


class HeaderBar(QFrame):
    teleop_toggled = pyqtSignal(bool)
    hold_clicked = pyqtSignal()
    clear_clicked = pyqtSignal()
    speed_scale_changed = pyqtSignal(float)
    main_view_switch_clicked = pyqtSignal()

    def __init__(
        self,
        descriptor: RobotDescriptor,
        cameras: tuple[CameraDescriptor, ...],
        *,
        initial_velocity_scale: float,
    ) -> None:
        super().__init__()
        self.setObjectName("header")
        self._descriptor = descriptor
        layout = QHBoxLayout(self)
        layout.setContentsMargins(12, 8, 12, 8)
        layout.setSpacing(18)

        identity = QVBoxLayout()
        title = QLabel("Multi-View Robot Teleoperation")
        title.setObjectName("applicationTitle")
        self._robot_label = QLabel(descriptor.display_name)
        self._robot_label.setObjectName("sectionTitle")
        self._mode_label = QLabel("Mode: Idle")
        self._mode_label.setObjectName("muted")
        identity.addWidget(title)
        identity.addWidget(self._robot_label)
        identity.addWidget(self._mode_label)
        self._main_view_button = QPushButton()
        self._main_view_button.setObjectName("mainViewButton")
        self._main_view_button.setFocusPolicy(Qt.FocusPolicy.NoFocus)
        self._main_view_button.setToolTip(
            "Switch the large view and camera-relative controls. "
            "Pending motion is cleared; start a new gesture to resume."
        )
        self._main_view_button.clicked.connect(self.main_view_switch_clicked.emit)
        self.set_main_view("front")
        identity.addWidget(self._main_view_button)
        layout.addLayout(identity, 2)

        poses = QGridLayout()
        poses.setHorizontalSpacing(10)
        actual_title = QLabel("ACTUAL TCP")
        actual_title.setObjectName("sectionTitle")
        target_title = QLabel("COMMANDED TARGET")
        target_title.setObjectName("sectionTitle")
        self._actual_pose = QLabel(PoseViewModel.from_pose(None).compact_text())
        self._target_pose = QLabel(PoseViewModel.from_pose(None).compact_text())
        poses.addWidget(actual_title, 0, 0)
        poses.addWidget(self._actual_pose, 1, 0)
        poses.addWidget(target_title, 2, 0)
        poses.addWidget(self._target_pose, 3, 0)
        layout.addLayout(poses, 5)

        right = QVBoxLayout()
        indicators = QHBoxLayout()
        self._robot_indicator = QLabel("● Robot")
        self._robot_indicator.setStyleSheet(DISCONNECTED_STYLE)
        indicators.addWidget(self._robot_indicator)
        self._camera_indicators: dict[str, QLabel] = {}
        for camera in cameras:
            indicator = QLabel(f"● {camera.role.title()}")
            indicator.setStyleSheet(DISCONNECTED_STYLE)
            self._camera_indicators[camera.camera_id] = indicator
            indicators.addWidget(indicator)
        right.addLayout(indicators)

        controls = QHBoxLayout()
        self._teleop_toggle = QCheckBox("Enable Teleop")
        self._teleop_toggle.toggled.connect(self.teleop_toggled.emit)
        self._teleop_toggle.setVisible(descriptor.capabilities.target_pose_command)
        controls.addWidget(self._teleop_toggle)
        self._hold_button = QPushButton("Hold")
        self._hold_button.setObjectName("holdButton")
        self._hold_button.clicked.connect(self.hold_clicked.emit)
        self._hold_button.setVisible(descriptor.capabilities.hold)
        controls.addWidget(self._hold_button)
        self._clear_button = QPushButton("Clear Pending")
        self._clear_button.setObjectName("clearButton")
        self._clear_button.clicked.connect(self.clear_clicked.emit)
        self._clear_button.setVisible(descriptor.capabilities.clear_pending_commands)
        controls.addWidget(self._clear_button)
        self._speed_widget = QWidget()
        speed_layout = QHBoxLayout(self._speed_widget)
        speed_layout.setContentsMargins(3, 0, 0, 0)
        speed_layout.addWidget(QLabel("Speed"))
        self._speed_slider = QSlider(Qt.Orientation.Horizontal)
        self._speed_slider.setRange(5, 100)
        initial_speed_percent = round(float(initial_velocity_scale) * 100.0)
        self._speed_slider.setValue(initial_speed_percent)
        self._speed_slider.setFixedWidth(100)
        self._speed_value = QLabel(f"{initial_speed_percent}%")
        self._speed_slider.valueChanged.connect(self._on_speed_value_changed)
        self._speed_slider.sliderReleased.connect(
            lambda: self.speed_scale_changed.emit(self._speed_slider.value() / 100.0)
        )
        speed_layout.addWidget(self._speed_slider)
        speed_layout.addWidget(self._speed_value)
        self._speed_widget.setVisible(descriptor.capabilities.speed_scale)
        controls.addWidget(self._speed_widget)
        right.addLayout(controls)
        layout.addLayout(right, 4)

    def set_main_view(self, role: str) -> None:
        other = "Side" if role == "front" else "Front"
        self._main_view_button.setText(f"Main: {role.title()}  →  Switch to {other}")

    def _on_speed_value_changed(self, value: int) -> None:
        self._speed_value.setText(f"{value}%")
        if not self._speed_slider.isSliderDown():
            self.speed_scale_changed.emit(value / 100.0)

    def update_snapshot(self, snapshot: SystemSnapshot) -> None:
        self._mode_label.setText(f"Mode: {snapshot.interaction_mode}")
        self._actual_pose.setText(PoseViewModel.from_pose(snapshot.actual_pose).compact_text())
        self._target_pose.setText(PoseViewModel.from_pose(snapshot.target_pose).compact_text())
        robot_state = snapshot.robot_state
        if robot_state is not None and robot_state.connected:
            if robot_state.enabled:
                self._robot_indicator.setText("● Robot Ready")
                self._robot_indicator.setStyleSheet(CONNECTED_STYLE)
            else:
                self._robot_indicator.setText("● Robot Connected")
                self._robot_indicator.setStyleSheet(WARNING_STYLE)
        else:
            self._robot_indicator.setText("● Robot Offline")
            self._robot_indicator.setStyleSheet(DISCONNECTED_STYLE)
        by_camera = {status.camera_id: status for status in snapshot.camera_statuses}
        for camera_id, indicator in self._camera_indicators.items():
            status = by_camera.get(camera_id)
            connected = status is not None and status.connected
            indicator.setStyleSheet(CONNECTED_STYLE if connected else DISCONNECTED_STYLE)
        with QSignalBlocker(self._teleop_toggle):
            self._teleop_toggle.setChecked(snapshot.teleop_enabled)
        valid_pose = (
            robot_state is not None
            and robot_state.connected
            and robot_state.actual_pose is not None
        )
        self._teleop_toggle.setEnabled(valid_pose or snapshot.teleop_enabled)
        self._hold_button.setEnabled(valid_pose)

    def force_teleop_state(self, enabled: bool) -> None:
        with QSignalBlocker(self._teleop_toggle):
            self._teleop_toggle.setChecked(enabled)
