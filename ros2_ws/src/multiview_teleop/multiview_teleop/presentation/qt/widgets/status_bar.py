from __future__ import annotations

from PyQt6.QtWidgets import QFrame, QHBoxLayout, QLabel

from ....application.system_state_store import SystemSnapshot
from ....domain.camera import CameraDescriptor


class TeleopStatusBar(QFrame):
    def __init__(self, cameras: tuple[CameraDescriptor, ...]) -> None:
        super().__init__()
        self.setObjectName("statusBar")
        self._camera_roles = {camera.camera_id: camera.role.title() for camera in cameras}
        self._main_role = "front"
        layout = QHBoxLayout(self)
        layout.setContentsMargins(9, 4, 9, 4)
        self._label = QLabel()
        self._label.setObjectName("muted")
        layout.addWidget(self._label)

    def set_main_view(self, role: str) -> None:
        self._main_role = role

    def update_snapshot(self, snapshot: SystemSnapshot) -> None:
        by_camera = {status.camera_id: status for status in snapshot.camera_statuses}
        parts: list[str] = [f"Main: {self._main_role.title()}"]
        for camera_id, role in self._camera_roles.items():
            status = by_camera.get(camera_id)
            parts.append(
                f"{role} {status.fps:.1f} FPS"
                if status is not None and status.connected
                else f"{role} Offline"
            )
        parts.append(f"Joints {snapshot.joint_update_rate_hz:.0f} Hz")
        if snapshot.main_pixel is None:
            parts.append("Pixel (—, —)")
        else:
            parts.append(
                f"Pixel ({snapshot.main_pixel[0]:.0f}, {snapshot.main_pixel[1]:.0f})"
            )
        parts.append("Teleop Enabled" if snapshot.teleop_enabled else "Teleop Disabled")
        parts.append(snapshot.interaction_mode)
        result = snapshot.command_result
        if result is None:
            parts.append("No command")
        else:
            parts.append(result.status.replace("_", " ").title())
        self._label.setText("  |  ".join(parts))
