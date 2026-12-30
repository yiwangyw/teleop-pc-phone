from __future__ import annotations

import math
from collections import deque

import pyqtgraph as pg
from PyQt6.QtCore import Qt
from PyQt6.QtWidgets import QCheckBox, QFrame, QHBoxLayout, QLabel, QVBoxLayout

from ....domain.joint import JointDescriptor, JointSample


class JointPlot(QFrame):
    _COLORS = (
        "#ef6a75",
        "#55aaff",
        "#58cf83",
        "#f3bd55",
        "#ba82ff",
        "#45d1d1",
        "#ff9255",
        "#9ad15b",
        "#e98ad6",
        "#91a7ff",
    )

    def __init__(self, joints: tuple[JointDescriptor, ...], history_seconds: float) -> None:
        super().__init__()
        self.setObjectName("jointPanel")
        self.setMinimumHeight(190)
        self.setMaximumHeight(270)
        self._joints = joints
        self._history_seconds = float(history_seconds)
        self._max_samples = max(1000, int(math.ceil(history_seconds * 500.0)))
        self._history: dict[str, deque[tuple[float, float]]] = {
            joint.name: deque(maxlen=self._max_samples) for joint in joints
        }
        self._last_timestamp: float | None = None
        self._curves: dict[str, object] = {}
        self._value_labels: dict[str, QLabel] = {}
        self._checkboxes: dict[str, QCheckBox] = {}

        layout = QVBoxLayout(self)
        layout.setContentsMargins(8, 5, 8, 5)
        layout.setSpacing(3)
        toolbar = QHBoxLayout()
        title = QLabel("JOINT POSITION TELEMETRY")
        title.setObjectName("sectionTitle")
        toolbar.addWidget(title)
        for index, joint in enumerate(joints):
            checkbox = QCheckBox(joint.display_name)
            checkbox.setChecked(True)
            checkbox.setStyleSheet(f"color: {self._COLORS[index % len(self._COLORS)]};")
            value_label = QLabel("—")
            value_label.setMinimumWidth(58)
            checkbox.toggled.connect(
                lambda visible, name=joint.name: self._set_curve_visible(name, visible)
            )
            self._checkboxes[joint.name] = checkbox
            self._value_labels[joint.name] = value_label
            toolbar.addWidget(checkbox)
            toolbar.addWidget(value_label)
        toolbar.addStretch(1)
        layout.addLayout(toolbar)

        self._plot = pg.PlotWidget()
        self._plot.setBackground("#0e151c")
        self._plot.showGrid(x=True, y=True, alpha=0.25)
        self._plot.setLabel("bottom", "Relative time", units="s")
        self._plot.setLabel("left", "Joint position", units="deg")
        self._plot.addLegend(offset=(8, 5))
        for index, joint in enumerate(joints):
            self._curves[joint.name] = self._plot.plot(
                [],
                [],
                pen=pg.mkPen(self._COLORS[index % len(self._COLORS)], width=1.5),
                name=joint.display_name,
            )
        layout.addWidget(self._plot, 1)
        self._unavailable = QLabel("Joint telemetry unavailable", self._plot)
        self._unavailable.setAlignment(Qt.AlignmentFlag.AlignCenter)
        self._unavailable.setStyleSheet(
            "background: rgba(14, 21, 28, 180); color: #8da0af; font-size: 14px;"
        )
        self._unavailable.show()

    def resizeEvent(self, event: object) -> None:
        super().resizeEvent(event)
        self._unavailable.setGeometry(self._plot.rect())

    def update_sample(self, sample: JointSample | None) -> None:
        if sample is None:
            self._show_unavailable()
            return
        positions = sample.positions_by_name()
        if any(joint.name not in positions for joint in self._joints):
            self._show_unavailable()
            return
        if self._last_timestamp is None or sample.timestamp > self._last_timestamp:
            for joint in self._joints:
                self._history[joint.name].append(
                    (sample.timestamp, positions[joint.name])
                )
            self._last_timestamp = sample.timestamp
        if self._last_timestamp is None:
            self._show_unavailable()
            return
        cutoff = self._last_timestamp - self._history_seconds
        for joint in self._joints:
            values = self._history[joint.name]
            while values and values[0][0] < cutoff:
                values.popleft()
            times = [timestamp - self._last_timestamp for timestamp, _ in values]
            positions_degrees = [math.degrees(position) for _, position in values]
            self._curves[joint.name].setData(times, positions_degrees)
            if values:
                self._value_labels[joint.name].setText(
                    f"{positions_degrees[-1]:+.1f}°"
                )
        self._plot.setXRange(-self._history_seconds, 0.0, padding=0.0)
        self._unavailable.hide()

    def _show_unavailable(self) -> None:
        self._last_timestamp = None
        for joint in self._joints:
            self._history[joint.name].clear()
            self._curves[joint.name].setData([], [])
            self._value_labels[joint.name].setText("—")
        self._unavailable.show()

    def _set_curve_visible(self, joint_name: str, visible: bool) -> None:
        self._curves[joint_name].setVisible(visible)
