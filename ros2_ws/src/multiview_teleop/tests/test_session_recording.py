import csv
from pathlib import Path
from types import SimpleNamespace

import pytest

from multiview_teleop.adapters.robots.ur_ros2 import backend
from multiview_teleop.bootstrap.config_loader import load_configuration


@pytest.fixture
def runtime_with_fake_ros(tmp_path, monkeypatch):
    monkeypatch.setattr(
        "teleop_recording.recorder.RecordingHotkey",
        lambda _start, _stop: SimpleNamespace(close=lambda: None),
    )
    config = load_configuration(Path(__file__).resolve().parents[1] / "config/application.yaml")
    runtime = backend.UrRos2Runtime(
        config.robot, {**config.robot_settings, "recording_directory": tmp_path},
    )
    subscriptions = {}
    modules = backend._load_ros_modules()
    node = SimpleNamespace(
        create_publisher=lambda *_args: SimpleNamespace(),
        create_subscription=lambda _type, topic, callback, _qos, **_kwargs: subscriptions.setdefault(topic, callback),
        create_client=lambda *_args: SimpleNamespace(service_is_ready=lambda: False),
        create_timer=lambda *_args, **_kwargs: None,
        destroy_node=lambda: None,
    )
    modules.update(
        rclpy=SimpleNamespace(ok=lambda: True, create_node=lambda _name: node),
        Buffer=lambda: None,
        TransformListener=lambda *_args: None,
        MultiThreadedExecutor=lambda **_kwargs: SimpleNamespace(
            add_node=lambda _node: None, shutdown=lambda **_kwargs: None,
        ),
    )
    monkeypatch.setattr(backend, "_load_ros_modules", lambda: modules)
    monkeypatch.setattr(runtime, "_configure_servo_before_spin", lambda: None)
    monkeypatch.setattr(runtime, "_start_tf_listener", lambda: None)
    yield runtime, subscriptions, modules
    runtime.shutdown()


def test_runtime_records_actual_feedback_only_after_toggle(runtime_with_fake_ros):
    runtime, subscriptions, modules = runtime_with_fake_ros
    runtime.start()
    recorder = runtime._recorder
    assert recorder.path is None
    assert not recorder.recording
    recorder.toggle()
    assert recorder.path.exists()
    runtime.start()
    assert runtime._recorder is recorder
    names = tuple(joint.name for joint in runtime.descriptor.joints)
    message = modules["JointState"]()
    message.name = list(reversed(names))
    message.position = list(reversed([0.1 * index for index in range(len(names))]))
    message.header.stamp.sec = 123
    subscriptions[runtime._settings["joint_state_topic"]](message)
    subscriptions["/ezgripper/position_percent"](SimpleNamespace(data=37.5))
    recorder.toggle()
    assert not recorder.recording
    assert recorder._stream.closed
    assert runtime._started
    runtime.shutdown()
    with recorder.path.open(newline="") as stream:
        rows = list(csv.DictReader(stream))
    assert rows[0]["joint_valid"] == "0"
    assert rows[-1]["joint_valid"] == "1"
    assert rows[-1]["gripper_position_percent"] == "37.5"
    assert rows[-1]["gripper_state"] == "partial"
    for index, name in enumerate(names):
        assert float(rows[-1][f"{name}_rad"]) == pytest.approx(0.1 * index)
    assert recorder._stream.closed
    assert not recorder._thread.is_alive()


def test_failed_servo_startup_does_not_create_csv(runtime_with_fake_ros, monkeypatch):
    runtime, _, _ = runtime_with_fake_ros
    def unavailable():
        raise RuntimeError("Servo unavailable")
    monkeypatch.setattr(runtime, "_configure_servo_before_spin", unavailable)
    with pytest.raises(RuntimeError, match="Servo unavailable"):
        runtime.start()
    runtime.shutdown()
    assert runtime._recorder.error is None
    assert runtime._recorder.path is None
    assert not runtime._recorder.recording
