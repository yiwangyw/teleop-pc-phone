from __future__ import annotations

import inspect
import logging
import queue
import threading
import time
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace

import pytest
from builtin_interfaces.msg import Time as TimeMessage

from multiview_teleop.adapters.robots.ur_ros2.backend import (
    UrRos2Runtime,
    _load_ros_modules,
    _validate_ur_settings,
)
from multiview_teleop.bootstrap.config_loader import load_configuration
from multiview_teleop.domain.joint import JointSample
from multiview_teleop.domain.pose import Pose3D
from multiview_teleop.domain.robot import RobotState


PACKAGE_ROOT = Path(__file__).resolve().parents[1]


class FakeFuture:
    def __init__(self) -> None:
        self._callbacks = []
        self._response = None

    def add_done_callback(self, callback) -> None:
        self._callbacks.append(callback)

    def result(self):
        return self._response

    def resolve(self, response) -> None:
        self._response = response
        for callback in tuple(self._callbacks):
            callback(self)


class FakeClient:
    def __init__(self) -> None:
        self.futures = []
        self.requests = []

    def service_is_ready(self) -> bool:
        return True

    def call_async(self, request):
        future = FakeFuture()
        self.requests.append(request)
        self.futures.append(future)
        return future


class FakePublisher:
    def __init__(self) -> None:
        self.messages = []

    def get_subscription_count(self) -> int:
        return 1

    def publish(self, message) -> None:
        self.messages.append(message)


class FakeNode:
    def get_clock(self):
        return SimpleNamespace(
            now=lambda: SimpleNamespace(
                to_msg=lambda: TimeMessage(sec=123, nanosec=456),
                nanoseconds=time.time_ns(),
            )
        )


def _runtime(*, workspace_enabled: bool = True) -> tuple[UrRos2Runtime, FakePublisher, FakePublisher, FakeClient, dict]:
    config = load_configuration(PACKAGE_ROOT / "config" / "application.yaml")
    descriptor = config.robot if workspace_enabled else replace(config.robot, workspace=None)
    runtime = UrRos2Runtime(descriptor, config.robot_settings)
    modules = _load_ros_modules()
    raw_publisher = FakePublisher()
    pose_publisher = FakePublisher()
    pause_client = FakeClient()
    runtime._modules = modules
    runtime._node = FakeNode()
    runtime._target_publisher = raw_publisher
    runtime._servo_pose_publisher = pose_publisher
    runtime._servo_pause_client = pause_client
    runtime._servo_pose_mode_ready = True
    runtime._tcp_frame_valid = True
    names = tuple(joint.name for joint in config.robot.joints)
    joint = JointSample(
        names=names,
        positions=(0.0,) * len(names),
        velocities=(0.0,) * len(names),
        efforts=None,
        timestamp=time.time(),
    )
    runtime._latest_joint = joint
    runtime._joint_received_monotonic = time.monotonic()
    runtime._latest_state = RobotState(
        actual_pose=Pose3D(-0.3, 0.0, 0.3, 0.0, 0.0, 0.0, 1.0, "base", time.time()),
        connected=True,
        enabled=True,
        moving=False,
        timestamp=time.time(),
    )
    return runtime, raw_publisher, pose_publisher, pause_client, modules


def target_message(modules, *, sequence: int, x: float, stamp: float):
    message = modules["CartesianTarget"]()
    whole = int(stamp)
    message.header.stamp.sec = whole
    message.header.stamp.nanosec = int(round((stamp - whole) * 1e9))
    message.header.frame_id = "base"
    message.input_sequence_id = sequence
    message.pose.position.x = x
    message.pose.position.y = 0.0
    message.pose.position.z = 0.3
    message.pose.orientation.w = 1.0
    return message


@pytest.mark.parametrize("fresh", [True, False])
def test_singularity_diagnostic_reports_feedback_freshness_without_motion(caplog, fresh):
    runtime, raw, pose, pause, _ = _runtime()
    # ROS imports can reconfigure the root logger; keep this capture independent.
    runtime._logger = logging.Logger("test.servo_singularity")
    runtime._logger.addHandler(caplog.handler)
    if not fresh:
        runtime._joint_received_monotonic = time.monotonic() - 10.0
    message = SimpleNamespace(code=2, message="Very close to a singularity, emergency stop")
    runtime._on_servo_status(message)
    if fresh:
        assert "joint_angles_deg=[" in caplog.text
        assert "wrist_2_joint=0.00" in caplog.text
    else:
        assert "no fresh joint feedback" in caplog.text
        assert "joint_angles_deg=[" not in caplog.text
    assert "Hold/reset the Cartesian target" in caplog.text
    count = len(caplog.records)
    runtime._on_servo_status(message)
    assert len(caplog.records) == count
    assert raw.messages == pose.messages == pause.requests == []


def test_profile_uses_streaming_reference_and_servo_pose_endpoint() -> None:
    config = load_configuration(PACKAGE_ROOT / "config" / "application.yaml")
    settings = _validate_ur_settings(config.robot, config.robot_settings)

    assert settings["input_target_topic"] == "/teleop/cartesian_target"
    assert settings["servo_pose_topic"] == "/teleop/servo_pose_target"
    assert settings["servo_node"] == "/servo_node"
    assert settings["base_frame"] == "base"
    assert settings["tip_link"] == "ezgripper_tcp"
    assert settings["tcp_frame_valid_topic"] == "/ezgripper/tcp_frame_valid"
    assert settings["reference_rate"] == 100.0
    assert settings["rolling_window_size"] == 4
    assert settings["gripper_open_service"] == "/ezgripper/open"
    assert settings["gripper_close_service"] == "/ezgripper/close"


@pytest.mark.parametrize("failure", [None, "joint", "tf_stale", "tf_missing", "program"])
def test_feedback_state_checks_tf_age_and_reports_loss_reason(caplog, failure):
    from geometry_msgs.msg import TransformStamped
    runtime, _raw, _pose, _pause, _modules = _runtime()
    runtime._logger = logging.Logger("test.feedback")
    runtime._logger.addHandler(caplog.handler)
    runtime._program_running = failure != "program"
    transform = TransformStamped()
    stamp = time.time() - (2.0 if failure == "tf_stale" else 0.02)
    transform.header.stamp.sec = int(stamp)
    transform.header.stamp.nanosec = int((stamp - int(stamp)) * 1e9)
    transform.transform.rotation.w = 1.0
    def lookup(*args):
        if failure == "tf_missing":
            raise RuntimeError("missing TCP transform")
        return transform
    runtime._tf_buffer = SimpleNamespace(lookup_transform=lookup)
    if failure == "joint":
        runtime._joint_received_monotonic = time.monotonic() - 2.0
    runtime._update_robot_state()
    assert runtime._latest_state.enabled is (failure is None)
    if failure:
        assert "UR feedback lost: joint_age=" in caplog.text
        assert "TCP TF=" in caplog.text
        assert f"program_running={failure != 'program'}" in caplog.text
        count = len(caplog.records)
        runtime._update_robot_state()
        assert len(caplog.records) == count
    else:
        assert not caplog.records


def test_feedback_and_state_groups_remain_runnable_during_control(monkeypatch):
    import teleop_recording
    from multiview_teleop.adapters.robots.ur_ros2 import backend
    from rclpy.callback_groups import MutuallyExclusiveCallbackGroup

    runtime, _raw, _pose, _pause, modules = _runtime()
    entities = {}
    default_group = MutuallyExclusiveCallbackGroup()
    class Entity:
        def __init__(self, group):
            self.callback_group = group
            group.add_entity(self)
    def register(callback, **kwargs):
        entity = Entity(kwargs.get("callback_group", default_group))
        entities[callback.__name__] = entity
        return entity
    node = SimpleNamespace(
        create_publisher=lambda *args: FakePublisher(),
        create_subscription=lambda kind, topic, callback, qos, **kwargs: register(callback, **kwargs),
        create_timer=lambda period, callback, **kwargs: register(callback, **kwargs),
        create_client=lambda *args: FakeClient(),
    )
    fake_modules = dict(modules)
    fake_modules.update(
        rclpy=SimpleNamespace(ok=lambda: True, create_node=lambda name: node),
        Buffer=lambda: object(), TransformListener=lambda *args: object(),
        MultiThreadedExecutor=lambda **kwargs: SimpleNamespace(add_node=lambda node: None),
    )
    monkeypatch.setattr(backend, "_load_ros_modules", lambda: fake_modules)
    monkeypatch.setattr(teleop_recording, "SessionRecorder", lambda *args, **kwargs: object())
    monkeypatch.setattr(runtime, "_configure_servo_before_spin", lambda: None)
    monkeypatch.setattr(runtime, "_start_tf_listener", lambda: None)
    runtime.start()

    control = entities["_control_tick"]
    target = entities["_on_cartesian_target"]
    feedback = entities["_on_joint_state"]
    state = entities["_update_robot_state"]
    assert control.callback_group.beginning_execution(control)
    try:
        assert not target.callback_group.can_execute(target)
        assert state.callback_group.beginning_execution(state)
        try:
            # A slow application state callback also cannot starve joint input.
            assert feedback.callback_group.can_execute(feedback)
        finally:
            state.callback_group.ending_execution(state)
    finally:
        control.callback_group.ending_execution(control)


def test_tf_feedback_runs_without_control_executor_and_shuts_down():
    runtime, _raw, _pose, _pause, modules = _runtime()
    pending = queue.Queue()
    received = threading.Event()
    cleaned_up = []
    tf_node = SimpleNamespace(
        context=object(), destroy_node=lambda: cleaned_up.append("node"),
    )
    nodes = []

    class FeedbackExecutor:
        def add_node(self, node):
            nodes.append(node)

        def spin(self):
            while (callback := pending.get()) is not None:
                callback()

        def shutdown(self, **kwargs):
            pending.put(None)

    def create_node(name, **kwargs):
        assert name == f"{runtime._settings['node_name']}_tf"
        assert kwargs["use_global_arguments"] is False
        return tf_node

    def create_listener(buffer, node):
        assert buffer is runtime._tf_buffer
        assert node is tf_node
        return SimpleNamespace(unregister=lambda: cleaned_up.append("listener"))

    runtime._rclpy = SimpleNamespace(create_node=create_node)
    modules.update(
        Buffer=lambda: SimpleNamespace(latest=None),
        TransformListener=create_listener,
        SingleThreadedExecutor=lambda **kwargs: FeedbackExecutor(),
    )
    runtime._start_tf_listener()
    thread = runtime._tf_thread
    try:
        assert nodes == [tf_node]
        assert runtime._node not in nodes

        def receive_transform():
            runtime._tf_buffer.latest = threading.current_thread()
            received.set()

        # Main control/state execution is not spun at all. TF must still drain.
        pending.put(receive_transform)
        assert received.wait(timeout=2.0)
        assert runtime._tf_buffer.latest is thread
    finally:
        runtime._stop_tf_listener()
    assert not thread.is_alive()
    assert cleaned_up == ["listener", "node"]
    runtime._stop_tf_listener()
    assert cleaned_up == ["listener", "node"]


def test_gripper_open_and_close_are_explicit_and_busy_safe() -> None:
    runtime, _raw, _pose, _pause, _modules = _runtime()
    open_client = FakeClient()
    close_client = FakeClient()
    results = []
    runtime._gripper_open_client = open_client
    runtime._gripper_close_client = close_client
    runtime.register_command_result_callback(results.append)

    first = runtime.close_gripper()
    busy = runtime.open_gripper()
    close_client.futures[-1].resolve(
        SimpleNamespace(success=True, message="close complete at 0.0%")
    )
    second = runtime.open_gripper()
    open_client.futures[-1].resolve(
        SimpleNamespace(success=True, message="open complete at 100.0%")
    )

    assert first.accepted and first.status == "gripper_close_requested"
    assert not busy.accepted and busy.status == "gripper_busy"
    assert second.accepted and second.status == "gripper_open_requested"
    assert [result.status for result in results] == [
        "gripper_closed",
        "gripper_opened",
    ]


def test_raw_sample_preserves_source_time_complete_pose_and_sequence() -> None:
    runtime, raw_publisher, _pose, _pause, _modules = _runtime()
    source_time = 10.25
    pose = Pose3D(-0.28, 0.02, 0.31, 0.1, -0.2, 0.3, 0.9, "base", source_time)

    result = runtime.publish_target_pose(pose, 17)

    assert result.accepted
    message = raw_publisher.messages[-1]
    assert message.input_sequence_id == 17
    assert message.header.stamp.sec == 10
    assert message.header.stamp.nanosec == 250_000_000
    assert message.header.frame_id == "base"
    assert (
        message.pose.position.x,
        message.pose.position.y,
        message.pose.position.z,
    ) == pytest.approx((-0.28, 0.02, 0.31))
    assert (
        message.pose.orientation.x,
        message.pose.orientation.y,
        message.pose.orientation.z,
        message.pose.orientation.w,
    ) == pytest.approx(pose.quaternion)


def test_control_tick_publishes_now_stamped_base_frame_pose_to_servo() -> None:
    runtime, _raw, pose_publisher, pause_client, modules = _runtime()
    runtime._on_cartesian_target(
        target_message(modules, sequence=1, x=-0.28, stamp=10.0)
    )
    runtime._last_reference_tick = time.monotonic() - 0.01

    runtime._control_tick()

    assert pause_client.requests[-1].data is False
    assert len(pose_publisher.messages) == 1
    command = pose_publisher.messages[-1]
    assert command.header.stamp.sec == 123
    assert command.header.stamp.nanosec == 456
    assert command.header.frame_id == "base"
    assert -0.30 < command.pose.position.x <= -0.28


@pytest.mark.parametrize("workspace_enabled", [True, False])
def test_reference_cannot_run_more_than_configured_lead_ahead(workspace_enabled) -> None:
    runtime, _raw, pose_publisher, _pause, modules = _runtime(workspace_enabled=workspace_enabled)
    runtime._on_cartesian_target(
        target_message(modules, sequence=2, x=-0.10, stamp=10.0)
    )
    runtime._last_reference_tick = time.monotonic() - 0.01

    runtime._control_tick()
    first_x = pose_publisher.messages[-1].pose.position.x
    runtime._last_reference_tick = time.monotonic() - 0.01
    runtime._control_tick()
    second_x = pose_publisher.messages[-1].pose.position.x

    assert first_x - (-0.30) <= 0.0200001
    assert second_x == pytest.approx(first_x, abs=2e-7)


def test_new_sequence_reconnects_from_current_published_reference() -> None:
    runtime, _raw, _pose, _pause, modules = _runtime()
    runtime._on_cartesian_target(
        target_message(modules, sequence=3, x=-0.28, stamp=10.0)
    )
    runtime._last_reference_tick = time.monotonic() - 0.01
    runtime._control_tick()
    current = runtime._reference.current_reference
    assert current is not None

    runtime._on_cartesian_target(
        target_message(modules, sequence=4, x=-0.32, stamp=11.0)
    )

    assert runtime._reference.sequence_id == 4
    assert runtime._reference.current_reference is not None
    assert runtime._reference.current_reference.x == pytest.approx(current.x)


def test_hold_clears_reference_and_pauses_servo_without_joint_command() -> None:
    runtime, _raw, pose_publisher, pause_client, modules = _runtime()
    runtime._on_cartesian_target(
        target_message(modules, sequence=5, x=-0.28, stamp=10.0)
    )

    result = runtime.hold()

    assert result.accepted and result.status == "hold_requested"
    assert runtime._reference.sequence_id is None
    assert pause_client.requests[-1].data is True
    assert pose_publisher.messages == []


@pytest.mark.parametrize("workspace_enabled", [True, False])
def test_feedback_loss_stops_sequence_and_pauses_servo(workspace_enabled) -> None:
    runtime, _raw, pose_publisher, pause_client, modules = _runtime(workspace_enabled=workspace_enabled)
    results = []
    runtime.register_command_result_callback(results.append)
    runtime._on_cartesian_target(
        target_message(modules, sequence=6, x=-0.28, stamp=10.0)
    )
    runtime._latest_state = RobotState(None, False, False, False, time.time())

    runtime._control_tick()

    assert runtime._reference.sequence_id is None
    assert pause_client.requests[-1].data is True
    assert pose_publisher.messages == []
    assert results[-1].status == "execution_stopped"


@pytest.mark.parametrize("workspace_enabled", [True, False])
def test_tcp_guard_loss_stops_sequence_and_pauses_servo(workspace_enabled) -> None:
    runtime, _raw, pose_publisher, pause_client, modules = _runtime(workspace_enabled=workspace_enabled)
    results = []
    runtime.register_command_result_callback(results.append)
    runtime._on_cartesian_target(
        target_message(modules, sequence=7, x=-0.28, stamp=10.0)
    )

    runtime._on_tcp_frame_valid(SimpleNamespace(data=False))

    assert runtime._reference.sequence_id is None
    assert pause_client.requests[-1].data is True
    assert pose_publisher.messages == []
    assert results[-1].status == "tcp_frame_invalid"


@pytest.mark.parametrize("workspace_enabled", [True, False])
def test_workspace_option_covers_publication_ingestion_and_reference(workspace_enabled) -> None:
    runtime, raw, servo, _pause, modules = _runtime(workspace_enabled=workspace_enabled)
    actual = runtime._latest_state.actual_pose.with_position(x=-0.61)
    runtime._latest_state = replace(runtime._latest_state, actual_pose=actual)
    target = actual.with_position(x=-0.62, timestamp=10.0)
    results = []
    runtime.register_command_result_callback(results.append)

    result = runtime.publish_target_pose(target, 8)
    assert result.accepted is (not workspace_enabled)
    runtime._on_cartesian_target(target_message(modules, sequence=8, x=-0.62, stamp=10.0))
    runtime._last_reference_tick = time.monotonic() - 0.01
    runtime._control_tick()

    if workspace_enabled:
        assert result.status == results[-1].status == "workspace_rejected"
        assert raw.messages == servo.messages == []
    else:
        assert len(raw.messages) == len(servo.messages) == 1
        assert raw.messages[0].pose.position.x == pytest.approx(-0.62)
        assert -0.62 <= servo.messages[0].pose.position.x < -0.60
        assert not any(not item.accepted for item in results)


def test_backend_contains_no_per_reference_ik_or_joint_trajectory_publisher() -> None:
    source = inspect.getsource(
        __import__(
            "multiview_teleop.adapters.robots.ur_ros2.backend",
            fromlist=["UrRos2Runtime"],
        )
    )

    assert "GetPositionIK" not in source
    assert "compute_ik" not in source
    assert "JointTrajectory" not in source
    assert "time_from_start" not in source
