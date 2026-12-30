from __future__ import annotations

from PyQt6.QtCore import Qt
from PyQt6.QtWidgets import QFrame, QGridLayout, QHBoxLayout, QLabel, QVBoxLayout

from ....application.input_controller import InputKeyBindings


class ControlGuide(QFrame):
    """A passive, configuration-backed legend beside the camera workspace."""

    def __init__(self, bindings: InputKeyBindings, *, rotation_frame: str) -> None:
        super().__init__()
        self.setObjectName("controlGuide")
        self.setFixedWidth(224)
        self.setFocusPolicy(Qt.FocusPolicy.NoFocus)
        layout = QVBoxLayout(self)
        layout.setContentsMargins(12, 12, 12, 12)
        layout.setSpacing(7)

        title = QLabel("Controls guide")
        title.setObjectName("guideTitle")
        layout.addWidget(title)
        self._main_view = QLabel()
        self._main_view.setObjectName("guideView")
        self.set_main_view("front")
        layout.addWidget(self._main_view)
        layout.addWidget(self._note("Enable Teleop, then click the\nmain image to control."))

        layout.addWidget(self._section("Rotation", "Hold key"))
        view_relative = rotation_frame == "view"
        keyboard = QFrame()
        keyboard.setFixedHeight(126)
        keys = QGridLayout(keyboard)
        keys.setContentsMargins(0, 0, 0, 0)
        keys.setSpacing(6)
        # Preserve the familiar QWE / ASD arrangement with configured key names.
        for row, column, key, action, axis in (
            (0, 0, bindings.roll_negative, "Roll −", "roll"),
            (0, 1, bindings.pitch_positive, "Pitch ↑" if view_relative else "Pitch +", "pitch"),
            (0, 2, bindings.roll_positive, "Roll +", "roll"),
            (1, 0, bindings.yaw_negative, "Yaw ←" if view_relative else "Yaw −", "yaw"),
            (1, 1, bindings.pitch_negative, "Pitch ↓" if view_relative else "Pitch −", "pitch"),
            (1, 2, bindings.yaw_positive, "Yaw →" if view_relative else "Yaw +", "yaw"),
        ):
            keys.addWidget(self._keycap(key, action, axis), row, column)
            keys.setColumnStretch(column, 1)
        layout.addWidget(keyboard)
        layout.addWidget(self._note(
            "Pitch / yaw: main camera view\nRoll: tool-local Z axis"
            if view_relative else "Roll / pitch / yaw: tool-local\nX / Y / Z axes, respectively."
        ))

        layout.addWidget(self._section("Gripper", "Press once"))
        gripper = QHBoxLayout()
        gripper.setSpacing(6)
        gripper.addWidget(self._keycap(bindings.gripper_close, "Close gripper", "gripper"), 1)
        gripper.addWidget(self._keycap(bindings.gripper_open, "Open gripper", "gripper"), 1)
        layout.addLayout(gripper)

        layout.addWidget(self._section("Movement", "Main image"))
        layout.addWidget(self._hint("Left drag", "Move in view ↔ ↕"))
        layout.addWidget(self._hint("Wheel ↑", "Away from camera"))
        layout.addWidget(self._hint("Wheel ↓", "Toward camera"))
        layout.addWidget(self._section("Views", ""))
        layout.addWidget(self._hint("Dbl-click", "Enlarge preview"))
        layout.addWidget(self._hint("Esc", "Restore views"))
        layout.addStretch(1)
        layout.addWidget(self._note("Keyboard / mouse reference"))

    def set_main_view(self, role: str) -> None:
        name = "Front" if role == "front" else "Side"
        self._main_view.setText(f"Main view · {name}")

    @staticmethod
    def _note(text: str) -> QLabel:
        label = QLabel(text)
        label.setObjectName("guideNote")
        label.setWordWrap(True)
        return label

    @staticmethod
    def _section(title: str, detail: str) -> QFrame:
        frame = QFrame()
        row = QHBoxLayout(frame)
        row.setContentsMargins(0, 3, 0, 0)
        label = QLabel(title)
        label.setObjectName("sectionTitle")
        row.addWidget(label)
        row.addStretch(1)
        note = ControlGuide._note(detail)
        row.addWidget(note)
        return frame

    @staticmethod
    def _keycap(key: str, action: str, axis: str) -> QFrame:
        frame = QFrame()
        frame.setObjectName("guideKeycap")
        frame.setProperty("axis", axis)
        frame.setFixedHeight(60)
        layout = QVBoxLayout(frame)
        layout.setContentsMargins(3, 5, 3, 5)
        layout.setSpacing(2)
        name = "SPACE" if key == " " else "TAB" if key == "\t" else key.strip().upper()
        label = QLabel({"SPACE": "Space", "TAB": "Tab"}.get(name, name))
        label.setObjectName("guideKey")
        label.setAlignment(Qt.AlignmentFlag.AlignCenter)
        layout.addWidget(label)
        description = QLabel(action)
        description.setObjectName("guideAction")
        description.setAlignment(Qt.AlignmentFlag.AlignCenter)
        layout.addWidget(description)
        frame.setAccessibleName(f"{label.text()}: {action}")
        return frame

    @staticmethod
    def _hint(key: str, action: str) -> QFrame:
        frame = QFrame()
        row = QHBoxLayout(frame)
        row.setContentsMargins(0, 0, 0, 0)
        row.setSpacing(8)
        label = QLabel(key)
        label.setObjectName("guideShortcut")
        label.setAlignment(Qt.AlignmentFlag.AlignCenter)
        label.setFixedWidth(68)
        row.addWidget(label)
        row.addWidget(QLabel(action), 1)
        return frame
