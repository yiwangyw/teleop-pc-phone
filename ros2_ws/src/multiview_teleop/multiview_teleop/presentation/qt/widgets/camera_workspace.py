from __future__ import annotations

from PyQt6.QtCore import Qt
from PyQt6.QtWidgets import QSplitter, QVBoxLayout, QWidget

from ....domain.camera import CameraDescriptor
from .video_panel import VideoPanel


class CameraWorkspace(QWidget):
    def __init__(self, descriptors: tuple[CameraDescriptor, ...]) -> None:
        super().__init__()
        by_role = {descriptor.role: descriptor for descriptor in descriptors}
        self.panels = {
            role: VideoPanel(descriptor, interactive=role == "front")
            for role, descriptor in by_role.items()
        }
        self._maximized_camera: str | None = None
        self._main_role = "front"
        self._outer = QSplitter(Qt.Orientation.Horizontal)
        self._right = QSplitter(Qt.Orientation.Vertical)
        self._outer.addWidget(self.panels["front"])
        self._right.addWidget(self.panels["top"])
        self._right.addWidget(self.panels["side"])
        self._outer.addWidget(self._right)
        self._outer.setStretchFactor(0, 72)
        self._outer.setStretchFactor(1, 28)
        self._outer.setSizes([1030, 400])
        self._right.setSizes([400, 400])
        layout = QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.addWidget(self._outer)
        for panel in self.panels.values():
            panel.maximize_requested.connect(self.toggle_maximize)
            panel.restore_requested.connect(self.restore_layout)

    @property
    def main_role(self) -> str:
        return self._main_role

    @property
    def main_panel(self) -> VideoPanel:
        return self.panels[self._main_role]

    def set_main_role(self, role: str) -> None:
        if role not in {"front", "side"}:
            raise ValueError("main view must be front or side")
        if role == self._main_role:
            return
        old_main = self.main_panel
        self._main_role = role
        # Moving existing widgets preserves their live frames and workers.
        self._outer.insertWidget(0, self.main_panel)
        self._right.addWidget(old_main)
        for panel_role, panel in self.panels.items():
            panel.set_interactive(panel_role == role)
        self.restore_layout()

    def toggle_maximize(self, camera_id: str) -> None:
        if self._maximized_camera == camera_id:
            self.restore_layout()
            return
        selected = next(
            (panel for panel in self.panels.values() if panel.descriptor.camera_id == camera_id),
            None,
        )
        if selected is None:
            return
        for panel in self.panels.values():
            panel.setVisible(panel is selected)
        self._right.setVisible(selected is not self.main_panel)
        self._maximized_camera = camera_id
        selected.setFocus(Qt.FocusReason.OtherFocusReason)

    def restore_layout(self) -> None:
        for panel in self.panels.values():
            panel.setVisible(True)
        self._right.setVisible(True)
        # QSplitter stores stretch on the widgets' size policies. A former
        # main panel must not retain its large stretch in the preview column.
        self._outer.setStretchFactor(0, 72)
        self._outer.setStretchFactor(1, 28)
        self._right.setStretchFactor(0, 1)
        self._right.setStretchFactor(1, 1)
        self._outer.setSizes([1030, 400])
        self._right.setSizes([400, 400])
        self._maximized_camera = None
