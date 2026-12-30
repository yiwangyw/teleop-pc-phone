"""Exercise front/side switching with calibrated mapping and fake robot ports."""

from dataclasses import replace

import numpy as np
import pytest
from PyQt6.QtCore import Qt
from PyQt6.QtTest import QTest
from PyQt6.QtWidgets import QApplication, QMessageBox

from multiview_teleop.adapters.mappings.existing_mapping_adapter import quat_to_matrix
from multiview_teleop.bootstrap import composition_root
from multiview_teleop.domain.command import CommandResult
from multiview_teleop.presentation.qt.main_window import MainWindow
from test_composition_calibration import desktop_config
from test_desktop_orientation import STEP, rx, ry, rz


@pytest.fixture
def runtime(desktop_config):
    value = composition_root.compose_application("unused.yaml")
    value.system_store.update_robot_state(value.backend.state_port.state)
    return value


def position(pose):
    return (pose.x, pose.y, pose.z)


def test_switch_clears_old_gesture_and_unsampled_target_then_maps_side(runtime):
    session, controller = runtime.session, runtime.input_controller
    assert session.set_enabled(True).accepted
    actual = runtime.system_store.snapshot().actual_pose
    controller.begin_drag(640., 360., 1280, 720)
    assert controller.drag_to(720., 360., 1280, 720).accepted
    controller.key_pressed("W")
    controller.rotation_tick()
    assert runtime.system_store.snapshot().target_pose != actual

    assert controller.select_main_camera("side").accepted
    assert runtime.trajectory.clear_count == 1
    assert runtime.backend.command_port.hold_count == 1
    assert session.enabled
    assert session.mode == "Ready"
    assert runtime.system_store.snapshot().front_pixel is None
    assert runtime.system_store.snapshot().target_pose == actual
    # Old mouse movement and held keys cannot generate another target.
    controller.set_main_focus(True)
    assert controller.drag_to(760., 360., 1280, 720) is None
    controller.rotation_tick()
    assert session.publish_target_sample() is None
    assert runtime.trajectory.poses == []

    controller.begin_drag(320., 180., 640, 360)
    assert controller.drag_to(360., 180., 640, 360).accepted
    assert session.publish_target_sample().accepted
    # 40 source pixels, EMA 0.35, fx 400, depth 0.3 -> +0.0105 base Y.
    np.testing.assert_allclose(position(runtime.trajectory.poses[-1]), (-0.3, 0.0105, 0.3))
    assert runtime.trajectory.poses[-1].quaternion == actual.quaternion


def test_wheel_uses_selected_depth_axis_and_new_reference(runtime):
    controller, session = runtime.input_controller, runtime.session
    session.set_enabled(True)
    for role, expected in (("side", (-0.295, 0., 0.3)), ("front", (-0.3, 0., 0.305))):
        assert controller.select_main_camera(role).accepted
        controller.set_main_focus(True)
        controller.wheel(1.)
        assert session.publish_target_sample().accepted
        np.testing.assert_allclose(position(runtime.trajectory.poses[-1]), expected)
    assert runtime.trajectory.generations == 2


def test_switch_replaces_view_rotation_axes_and_keeps_tcp_roll(runtime):
    controller, session = runtime.input_controller, runtime.session
    session.set_enabled(True)
    side_optical = np.array([[0., 0., 1.], [1., 0., 0.], [0., 1., 0.]])
    for role, optical in (("side", side_optical), ("front", np.eye(3))):
        assert controller.select_main_camera(role).accepted
        controller.set_main_focus(True)
        for key in "WDE":
            controller.key_pressed(key)
        controller.rotation_tick()
        session.publish_target_sample()
        view = optical @ np.diag([1., -1., -1.])
        expected = view @ ry(STEP) @ rx(-STEP) @ view.T @ rz(STEP)
        np.testing.assert_allclose(quat_to_matrix(runtime.trajectory.poses[-1].quaternion), expected, atol=1e-14)
        np.testing.assert_allclose(position(runtime.trajectory.poses[-1]), (-0.3, 0., 0.3))


def test_selection_while_disabled_does_not_enable_or_command_robot(runtime):
    assert runtime.input_controller.select_main_camera("side").accepted
    runtime.input_controller.set_main_focus(True)
    runtime.input_controller.wheel(1.)
    runtime.input_controller.begin_drag(320., 180., 640, 360)
    assert not runtime.session.enabled
    assert runtime.session.publish_target_sample() is None
    assert runtime.backend.command_port.hold_count == 0
    assert runtime.trajectory.poses == []


def test_invalid_or_unchanged_selection_preserves_active_gesture(runtime):
    runtime.session.set_enabled(True)
    controller = runtime.input_controller
    controller.begin_drag(640., 360., 1280, 720)
    assert not controller.select_main_camera("top").accepted
    assert controller.select_main_camera("front").accepted
    assert controller.active_camera_id == "front"
    assert controller.drag_to(720., 360., 1280, 720).accepted
    assert runtime.trajectory.clear_count == 0


def test_tool_frame_rotation_remains_tool_relative_after_switch(desktop_config, monkeypatch):
    config, _ = desktop_config
    config = replace(config, control=replace(config.control, rotation_frame="tool"))
    monkeypatch.setattr(composition_root, "load_configuration", lambda *args: config)
    runtime = composition_root.compose_application("unused.yaml")
    runtime.session.set_enabled(True)
    assert runtime.input_controller.select_main_camera("side").accepted
    runtime.input_controller.set_main_focus(True)
    runtime.input_controller.key_pressed("W")
    runtime.input_controller.rotation_tick()
    runtime.session.publish_target_sample()
    np.testing.assert_allclose(quat_to_matrix(runtime.trajectory.poses[-1].quaternion), ry(STEP), atol=1e-14)


@pytest.mark.parametrize("failure", ["hold", "state"])
def test_failed_switch_keeps_view_and_discards_stale_target(runtime, monkeypatch, failure):
    runtime.session.set_enabled(True)
    controller = runtime.input_controller
    controller.begin_drag(640., 360., 1280, 720)
    controller.drag_to(720., 360., 1280, 720)
    if failure == "hold":
        monkeypatch.setattr(runtime.backend.command_port, "hold", lambda: CommandResult.rejected("hold_failed", "test failure"))
    else:
        runtime.backend.state_port.state = None
    assert not controller.select_main_camera("side").accepted
    assert controller.active_camera_id == "front"
    assert controller.drag_to(760., 360., 1280, 720) is None
    assert runtime.session.publish_target_sample() is None


@pytest.fixture(scope="module")
def qt_app():
    with pytest.MonkeyPatch.context() as patch:
        patch.setenv("QT_QPA_PLATFORM", "offscreen")
        app = QApplication.instance() or QApplication([])
        yield app


@pytest.fixture
def window(runtime, qt_app):
    value = MainWindow(
        runtime.config, runtime.session, runtime.input_controller,
        runtime.system_store, {}, lambda stop: None, lambda: None,
    )
    # Show the real widgets without starting cameras, ROS, or hardware timers.
    value._workers_started = True
    value.show()
    for panel in value._workspace.panels.values():
        panel.set_frame(np.zeros((panel.descriptor.height, panel.descriptor.width, 3), dtype=np.uint8))
    qt_app.processEvents()
    yield value
    value.close()
    qt_app.processEvents()


def test_button_swaps_layout_input_markers_and_maximize(window, runtime, qt_app):
    workspace = window._workspace
    runtime.session.set_enabled(True)
    for role in ("side", "front", "side", "front"):
        old_panel = workspace.main_panel
        old_panel.set_target_marker(20., 20.)
        QTest.mouseClick(window._header._main_view_button, Qt.MouseButton.LeftButton)
        qt_app.processEvents()
        main = workspace.panels[role]
        assert workspace.main_panel is main
        assert workspace._outer.widget(0) is main
        assert workspace._right.widget(0) is workspace.panels["top"]
        assert workspace._right.widget(1) is old_panel
        assert abs(workspace.panels["top"].height() - old_panel.height()) <= 1
        assert runtime.input_controller.active_camera_id == main.descriptor.camera_id
        assert f"Main: {role.title()}" in window._header._main_view_button.text()
        assert f"Main: {role.title()}" in window._status._label.text()
        assert main._interactive and not old_panel._interactive
        assert main.hasFocus()
        assert old_panel._target_marker is None

        # Even stale signals from the former main view are ignored.
        old_panel.drag_started.emit(320., 180., 640, 360)
        old_panel.drag_moved.emit(360., 180., 640, 360)
        old_panel.input_key_pressed.emit("W")
        old_panel.wheel_steps.emit(1.)
        runtime.input_controller.rotation_tick()
        assert runtime.session.publish_target_sample() is None

        center = main._image_rect.center().toPoint()
        QTest.mousePress(main, Qt.MouseButton.LeftButton, pos=center)
        assert runtime.session.mode == "XY Drag"
        main.drag_moved.emit(main.descriptor.width / 2 + 40, main.descriptor.height / 2, main.descriptor.width, main.descriptor.height)
        assert main._target_marker is not None
        QTest.mouseRelease(main, Qt.MouseButton.LeftButton, pos=center)
        assert runtime.session.publish_target_sample().accepted
        QTest.keyClick(main, Qt.Key.Key_Tab)

        workspace.toggle_maximize(old_panel.descriptor.camera_id)
        assert old_panel.isVisible() and main.isHidden()
        QTest.keyClick(old_panel, Qt.Key.Key_Escape)
        assert all(panel.isVisible() for panel in workspace.panels.values())
        assert workspace._outer.widget(0) is main


def test_switch_from_maximized_top_restores_layout(window, qt_app):
    workspace = window._workspace
    workspace.toggle_maximize(workspace.panels["top"].descriptor.camera_id)
    QTest.mouseClick(window._header._main_view_button, Qt.MouseButton.LeftButton)
    qt_app.processEvents()
    assert workspace.main_role == "side"
    assert workspace._maximized_camera is None
    assert all(panel.isVisible() for panel in workspace.panels.values())


def test_failed_switch_does_not_change_ui(window, runtime, monkeypatch):
    runtime.session.set_enabled(True)
    runtime.backend.state_port.state = None
    warnings = []
    monkeypatch.setattr(QMessageBox, "warning", lambda *args: warnings.append(args))
    QTest.mouseClick(window._header._main_view_button, Qt.MouseButton.LeftButton)
    assert window._workspace.main_role == "front"
    assert "Main: Front" in window._header._main_view_button.text()
    assert len(warnings) == 1
