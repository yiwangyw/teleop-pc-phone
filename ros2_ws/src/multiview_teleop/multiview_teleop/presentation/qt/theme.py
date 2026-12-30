DARK_STYLESHEET = """
QMainWindow, QWidget {
    background-color: #10161d;
    color: #e7edf3;
    font-family: "Noto Sans", "DejaVu Sans", sans-serif;
    font-size: 12px;
}
QFrame#header, QFrame#statusBar, QFrame#videoPanel, QFrame#jointPanel, QFrame#controlGuide {
    background-color: #151e27;
    border: 1px solid #2b3946;
    border-radius: 4px;
}
QLabel#applicationTitle { font-size: 17px; font-weight: 700; color: #ffffff; }
QLabel#sectionTitle { color: #a9b8c5; font-weight: 700; }
QLabel#muted { color: #8da0af; }
QFrame#controlGuide QWidget {
    background-color: transparent;
    font-family: "Noto Sans", "Noto Sans CJK SC", "DejaVu Sans", sans-serif;
}
QLabel#guideTitle { font-size: 17px; font-weight: 700; color: #ffffff; }
QFrame#controlGuide QLabel#guideView { background-color: #203346; color: #8ed0ff; border-radius: 4px; padding: 6px; }
QLabel#guideNote { color: #8da0af; font-size: 11px; }
QFrame#controlGuide QFrame#guideKeycap {
    background-color: #1d2a36;
    border: 1px solid #3a5063;
    border-bottom: 3px solid #3a5063;
    border-radius: 6px;
}
QFrame#controlGuide QFrame#guideKeycap[axis="roll"] { border-color: #8670aa; }
QFrame#controlGuide QFrame#guideKeycap[axis="pitch"] { border-color: #427fa4; }
QFrame#controlGuide QFrame#guideKeycap[axis="yaw"] { border-color: #499980; }
QFrame#controlGuide QFrame#guideKeycap[axis="gripper"] { border-color: #aa874b; }
QLabel#guideKey { font-size: 19px; font-weight: 700; color: #f3f7fb; }
QLabel#guideAction { font-size: 11px; }
QFrame#guideKeycap[axis="roll"] QLabel#guideAction { color: #ceb1ff; }
QFrame#guideKeycap[axis="pitch"] QLabel#guideAction { color: #8ed0ff; }
QFrame#guideKeycap[axis="yaw"] QLabel#guideAction { color: #8cdec0; }
QFrame#guideKeycap[axis="gripper"] QLabel#guideAction { color: #edc682; }
QFrame#controlGuide QLabel#guideShortcut {
    background-color: #1d2a36;
    border: 1px solid #3a5063;
    border-radius: 4px;
    padding: 4px 0;
}
QPushButton, QToolButton {
    background-color: #22303d;
    border: 1px solid #3a4d5e;
    border-radius: 4px;
    padding: 5px 9px;
}
QPushButton:hover, QToolButton:hover { background-color: #2b3c4b; }
QPushButton:pressed { background-color: #18232d; }
QPushButton:disabled { color: #64737f; background-color: #19222b; }
QPushButton#holdButton { border-color: #d09238; color: #ffd28a; }
QPushButton#clearButton { border-color: #9c5660; color: #f2a7b0; }
QCheckBox { spacing: 5px; }
QCheckBox::indicator { width: 15px; height: 15px; }
QSlider::groove:horizontal { height: 5px; background: #2b3946; border-radius: 2px; }
QSlider::handle:horizontal { width: 14px; margin: -5px 0; background: #49a6e9; border-radius: 7px; }
QSplitter::handle { background-color: #0c1117; width: 5px; height: 5px; }
QToolTip { background: #23313e; color: #f4f7fa; border: 1px solid #4c6173; }
"""

CONNECTED_STYLE = "color: #65d48a; font-weight: 700;"
DISCONNECTED_STYLE = "color: #f07178; font-weight: 700;"
WARNING_STYLE = "color: #f2bd61; font-weight: 700;"
