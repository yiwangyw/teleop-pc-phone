from __future__ import annotations

import logging
import math
import threading
import time
from collections.abc import Callable, Mapping
from typing import Any

from ....adapters.trajectories.cartesian_path import (
    CartesianTargetSample,
    StreamingCartesianReference,
)
from ....domain.command import CommandResult
from ....domain.errors import ConfigurationError
from ....domain.joint import JointSample
from ....domain.pose import Pose3D
from ....domain.robot import RobotDescriptor, RobotState
from .command_adapter import UrRobotCommandAdapter
from .message_conversion import (
    joint_sample_from_message,
    message_timestamp,
    pose_from_transform,
    pose_to_message,
)
from .state_adapter import UrRobotStateAdapter


_SERVO_STARTUP_TIMEOUT = 10.0
_SERVO_REQUEST_TIMEOUT = 3.0


class UrRos2Runtime:
    """Real-robot ROS runtime with a Python Cartesian reference generator."""

    def __init__(self, descriptor: RobotDescriptor, settings: Mapping[str, Any]) -> None:
        self.descriptor = descriptor
        self._settings = _validate_ur_settings(descriptor, settings)
        self._lock = threading.RLock()
        self._logger = logging.getLogger(__name__)
        self._state_callbacks: list[Callable[[RobotState], None]] = []
        self._joint_callbacks: list[Callable[[JointSample], None]] = []
        self._connection_callbacks: list[Callable[[bool], None]] = []
        self._command_callbacks: list[Callable[[CommandResult], None]] = []
        self._latest_state: RobotState | None = None
        self._latest_joint: JointSample | None = None
        self._joint_received_monotonic = 0.0
        self._program_running = False
        self._tcp_frame_valid = False
        self._connected = False
        self._started = False
        self._shutdown = False
        self._owns_rclpy = False

        self._reference = StreamingCartesianReference(
            rolling_window_size=int(self._settings["rolling_window_size"]),
            reference_rate=float(self._settings["reference_rate"]),
            target_buffer_delay=float(self._settings["target_buffer_delay"]),
            catchup_enter_delay=float(self._settings["catchup_enter_delay"]),
            catchup_exit_delay=float(self._settings["catchup_exit_delay"]),
            maximum_command_age=float(self._settings["maximum_command_age"]),
            max_position_lead=float(self._settings["max_position_lead"]),
            max_orientation_lead=float(self._settings["max_orientation_lead"]),
            catchup_rate=float(self._settings["catchup_rate"]),
        )
        self._latest_sequence_id: int | None = None
        self._blocked_sequence_id: int | None = None
        self._last_catch_up = False
        self._last_reference_tick = 0.0
        self._servo_pose_mode_ready = False
        self._servo_paused = True
        self._last_servo_status_code: int | None = None

        self._modules: dict[str, Any] = {}
        self._rclpy: Any | None = None
        self._node: Any | None = None
        self._executor: Any | None = None
        self._feedback_group: Any | None = None
        self._state_group: Any | None = None
        self._tf_buffer: Any | None = None
        self._tf_listener: Any | None = None
        self._tf_node: Any | None = None
        self._tf_executor: Any | None = None
        self._tf_thread: threading.Thread | None = None
        self._target_publisher: Any | None = None
        self._servo_pose_publisher: Any | None = None
        self._servo_switch_client: Any | None = None
        self._servo_pause_client: Any | None = None
        self._speed_client: Any | None = None
        self._gripper_open_client: Any | None = None
        self._gripper_close_client: Any | None = None
        self._gripper_command_pending = False
        self._recorder: Any | None = None

    def start(self) -> None:
        with self._lock:
            if self._started:
                return
            if self._shutdown:
                raise RuntimeError("UR ROS 2 runtime cannot restart after shutdown")
            from teleop_recording import DEFAULT_OUTPUT_DIRECTORY, SessionRecorder

            self._recorder = SessionRecorder(
                str(self._settings["node_name"]),
                tuple(joint.name for joint in self.descriptor.joints),
                output_directory=self._settings.get("recording_directory", DEFAULT_OUTPUT_DIRECTORY),
                joint_timeout_s=float(self._settings["joint_state_timeout_s"]),
            )
            self._modules = _load_ros_modules()
            self._rclpy = self._modules["rclpy"]
            if not self._rclpy.ok():
                self._rclpy.init(args=None)
                self._owns_rclpy = True
            self._node = self._rclpy.create_node(str(self._settings["node_name"]))
            # The default mutually exclusive group still serializes target
            # ingestion and reference generation. Feedback must remain runnable
            # while those callbacks or application state callbacks are busy.
            self._feedback_group = self._modules["MutuallyExclusiveCallbackGroup"]()
            self._state_group = self._modules["MutuallyExclusiveCallbackGroup"]()

            self._target_publisher = self._node.create_publisher(
                self._modules["CartesianTarget"],
                str(self._settings["input_target_topic"]),
                1000,
            )
            self._node.create_subscription(
                self._modules["CartesianTarget"],
                str(self._settings["input_target_topic"]),
                self._on_cartesian_target,
                1000,
            )
            self._servo_pose_publisher = self._node.create_publisher(
                self._modules["PoseStamped"],
                str(self._settings["servo_pose_topic"]),
                10,
            )
            self._node.create_subscription(
                self._modules["JointState"],
                str(self._settings["joint_state_topic"]),
                self._on_joint_state,
                self._modules["qos_profile_sensor_data"],
                callback_group=self._feedback_group,
            )
            self._node.create_subscription(
                self._modules["Float64"],
                str(self._settings.get("gripper_position_topic", "/ezgripper/position_percent")),
                self._on_gripper_state,
                self._modules["qos_profile_sensor_data"],
                callback_group=self._feedback_group,
            )
            program_qos = self._modules["QoSProfile"](
                depth=1,
                reliability=self._modules["ReliabilityPolicy"].RELIABLE,
                durability=self._modules["DurabilityPolicy"].TRANSIENT_LOCAL,
            )
            self._node.create_subscription(
                self._modules["Bool"],
                str(self._settings["robot_program_running_topic"]),
                self._on_program_running,
                program_qos,
                callback_group=self._feedback_group,
            )
            self._node.create_subscription(
                self._modules["Bool"],
                str(self._settings["tcp_frame_valid_topic"]),
                self._on_tcp_frame_valid,
                program_qos,
                callback_group=self._feedback_group,
            )
            servo_name = str(self._settings["servo_node"]).rstrip("/")
            self._node.create_subscription(
                self._modules["ServoStatus"],
                f"{servo_name}/status",
                self._on_servo_status,
                10,
                callback_group=self._feedback_group,
            )
            self._servo_switch_client = self._node.create_client(
                self._modules["ServoCommandType"],
                f"{servo_name}/switch_command_type",
            )
            self._servo_pause_client = self._node.create_client(
                self._modules["SetBool"], f"{servo_name}/pause_servo"
            )
            self._speed_client = self._node.create_client(
                self._modules["SetSpeedSliderFraction"],
                str(self._settings["speed_slider_service"]),
            )
            self._gripper_open_client = self._node.create_client(
                self._modules["Trigger"],
                str(self._settings["gripper_open_service"]),
            )
            self._gripper_close_client = self._node.create_client(
                self._modules["Trigger"],
                str(self._settings["gripper_close_service"]),
            )
            self._start_tf_listener()

            self._configure_servo_before_spin()
            self._node.create_timer(
                1.0 / float(self._settings["pose_update_hz"]),
                self._update_robot_state,
                callback_group=self._state_group,
            )
            self._node.create_timer(
                1.0 / float(self._settings["reference_rate"]), self._control_tick
            )
            self._executor = self._modules["MultiThreadedExecutor"](num_threads=4)
            self._executor.add_node(self._node)
            self._started = True
            self._logger.info(
                "Cartesian Servo teleop started: raw=%s %.1fHz reference=%s %.1fHz "
                "frames=%s->%s",
                self._settings["input_target_topic"],
                self._settings["input_sample_hz"],
                self._settings["servo_pose_topic"],
                self._settings["reference_rate"],
                self.descriptor.base_frame,
                self.descriptor.tool_frame,
            )

    def _start_tf_listener(self) -> None:
        # /tf also carries the UR controller's 500 Hz TCP transform. Sharing
        # the control executor can queue old TF callbacks even while joint
        # feedback remains fresh. Drain TF independently of control/state work.
        self._tf_buffer = self._modules["Buffer"]()
        self._tf_node = self._rclpy.create_node(
            f"{self._settings['node_name']}_tf",
            use_global_arguments=False,
            enable_rosout=False,
            start_parameter_services=False,
        )
        self._tf_listener = self._modules["TransformListener"](
            self._tf_buffer, self._tf_node
        )
        self._tf_executor = self._modules["SingleThreadedExecutor"](
            context=self._tf_node.context
        )
        self._tf_executor.add_node(self._tf_node)
        self._tf_thread = threading.Thread(
            target=self._spin_tf,
            args=(self._tf_executor,),
            name=f"{self._settings['node_name']}-tf",
            daemon=True,
        )
        self._tf_thread.start()

    def _spin_tf(self, executor: Any) -> None:
        try:
            executor.spin()
        except self._modules["ExternalShutdownException"]:
            pass
        except Exception:
            # A stopped listener leaves TF timestamps stale, so the existing
            # freshness check still stops motion rather than reusing old poses.
            self._logger.exception("UR TF listener stopped unexpectedly")

    def _stop_tf_listener(self) -> None:
        executor, thread = self._tf_executor, self._tf_thread
        if executor is not None:
            executor.shutdown(timeout_sec=2.0)
        if thread is not None and thread.ident is not None:
            thread.join(timeout=2.0)
        if self._tf_listener is not None:
            self._tf_listener.unregister()
            self._tf_listener = None
        if self._tf_node is not None:
            self._tf_node.destroy_node()
            self._tf_node = None
        self._tf_executor = None
        self._tf_thread = None

    def _configure_servo_before_spin(self) -> None:
        if self._node is None or self._rclpy is None:
            raise RuntimeError("ROS node is unavailable")
        switch = self._servo_switch_client
        pause = self._servo_pause_client
        if switch is None or not switch.wait_for_service(
            timeout_sec=_SERVO_STARTUP_TIMEOUT
        ):
            raise RuntimeError("MoveIt Servo command-mode service is unavailable")
        if pause is None or not pause.wait_for_service(
            timeout_sec=_SERVO_STARTUP_TIMEOUT
        ):
            raise RuntimeError("MoveIt Servo pause service is unavailable")

        switch_request = self._modules["ServoCommandType"].Request()
        switch_request.command_type = getattr(switch_request, "POSE", 2)
        switch_future = switch.call_async(switch_request)
        self._rclpy.spin_until_future_complete(
            self._node, switch_future, timeout_sec=_SERVO_REQUEST_TIMEOUT
        )
        switch_response = switch_future.result() if switch_future.done() else None
        if switch_response is None or not bool(switch_response.success):
            raise RuntimeError("MoveIt Servo rejected pose command mode")

        pause_request = self._modules["SetBool"].Request()
        pause_request.data = True
        pause_future = pause.call_async(pause_request)
        self._rclpy.spin_until_future_complete(
            self._node, pause_future, timeout_sec=_SERVO_REQUEST_TIMEOUT
        )
        pause_response = pause_future.result() if pause_future.done() else None
        if pause_response is None or not bool(pause_response.success):
            raise RuntimeError("MoveIt Servo could not be paused during startup")
        self._servo_pose_mode_ready = True
        self._servo_paused = True

    def spin(self, stop_event: threading.Event) -> None:
        if not self._started or self._executor is None:
            raise RuntimeError("UR ROS runtime must be started before spinning")
        while not stop_event.is_set() and self._rclpy is not None and self._rclpy.ok():
            self._executor.spin_once(timeout_sec=0.1)

    def shutdown(self) -> None:
        with self._lock:
            if self._shutdown:
                return
            self._shutdown = True
            self._reference.stop()
            self._request_servo_pause_locked(True)
            executor = self._executor
            node = self._node
            self._executor = None
            self._node = None
        if executor is not None:
            try:
                executor.shutdown(timeout_sec=2.0)
            except Exception:
                self._logger.exception("ROS executor shutdown failed")
        try:
            self._stop_tf_listener()
            if node is not None:
                node.destroy_node()
            if self._owns_rclpy and self._rclpy is not None and self._rclpy.ok():
                self._rclpy.shutdown()
        finally:
            if self._recorder is not None:
                self._recorder.close()

    def register_robot_state_callback(self, callback: Callable[[RobotState], None]) -> None:
        with self._lock:
            self._state_callbacks.append(callback)

    def register_joint_state_callback(self, callback: Callable[[JointSample], None]) -> None:
        with self._lock:
            self._joint_callbacks.append(callback)

    def register_connection_callback(self, callback: Callable[[bool], None]) -> None:
        with self._lock:
            self._connection_callbacks.append(callback)

    def register_command_result_callback(
        self, callback: Callable[[CommandResult], None]
    ) -> None:
        with self._lock:
            self._command_callbacks.append(callback)

    def get_latest_robot_state(self) -> RobotState | None:
        with self._lock:
            return self._latest_state

    def get_latest_joint_sample(self) -> JointSample | None:
        with self._lock:
            return self._latest_joint

    def publish_target_pose(
        self, pose: Pose3D, input_sequence_id: int
    ) -> CommandResult:
        if input_sequence_id < 0:
            return CommandResult.rejected(
                "invalid_sequence", "input sequence ID must be non-negative"
            )
        validation = self._validate_target(pose)
        if validation is not None:
            return validation
        with self._lock:
            publisher = self._target_publisher
        if publisher is None:
            return CommandResult.rejected("robot_unavailable", "ROS node is unavailable")
        message = self._modules["CartesianTarget"]()
        _set_time_message(message.header.stamp, pose.timestamp)
        message.header.frame_id = pose.frame_id
        message.input_sequence_id = int(input_sequence_id)
        message.pose.position.x = pose.x
        message.pose.position.y = pose.y
        message.pose.position.z = pose.z
        message.pose.orientation.x = pose.qx
        message.pose.orientation.y = pose.qy
        message.pose.orientation.z = pose.qz
        message.pose.orientation.w = pose.qw
        publisher.publish(message)
        return CommandResult.accepted_result(
            "target_sample_published", f"input sequence {input_sequence_id}"
        )

    def _validate_target(self, pose: Pose3D) -> CommandResult | None:
        with self._lock:
            state = self._latest_state
            publisher = self._servo_pose_publisher
            servo_ready = self._servo_pose_mode_ready
            tcp_frame_valid = self._tcp_frame_valid
        if state is None or not state.connected or state.actual_pose is None:
            return CommandResult.rejected(
                "robot_unavailable", "live robot feedback is unavailable"
            )
        if not state.enabled:
            return CommandResult.rejected(
                "robot_not_enabled", "the UR External Control program is not running"
            )
        if pose.frame_id != self.descriptor.base_frame:
            return CommandResult.rejected(
                "wrong_frame", "target pose is not in the configured robot base frame"
            )
        workspace = self.descriptor.workspace
        if workspace is not None and not workspace.contains(pose.x, pose.y, pose.z):
            return CommandResult.rejected(
                "workspace_rejected", "target is outside the configured workspace"
            )
        if not servo_ready:
            return CommandResult.rejected(
                "servo_unavailable", "MoveIt Servo pose mode is unavailable"
            )
        if not tcp_frame_valid:
            return CommandResult.rejected(
                "tcp_frame_invalid", "EZGripper TCP does not match the pendant TCP"
            )
        if (
            bool(self._settings["require_command_subscriber"])
            and (publisher is None or publisher.get_subscription_count() < 1)
        ):
            return CommandResult.rejected(
                "command_endpoint_unavailable",
                f"no subscriber on {self._settings['servo_pose_topic']}",
            )
        return None

    def _on_cartesian_target(self, message: Any) -> None:
        try:
            pose_message = message.pose
            sample = CartesianTargetSample(
                pose=Pose3D(
                    x=float(pose_message.position.x),
                    y=float(pose_message.position.y),
                    z=float(pose_message.position.z),
                    qx=float(pose_message.orientation.x),
                    qy=float(pose_message.orientation.y),
                    qz=float(pose_message.orientation.z),
                    qw=float(pose_message.orientation.w),
                    frame_id=str(message.header.frame_id),
                    timestamp=message_timestamp(message),
                ),
                input_sequence_id=int(message.input_sequence_id),
            )
        except (TypeError, ValueError) as exc:
            self._notify_command_result(
                CommandResult.rejected("invalid_target_sample", str(exc))
            )
            return
        if sample.pose.frame_id != self.descriptor.base_frame:
            self._notify_command_result(
                CommandResult.rejected("wrong_frame", sample.pose.frame_id)
            )
            return
        workspace = self.descriptor.workspace
        if workspace is not None and not workspace.contains(
            sample.pose.x, sample.pose.y, sample.pose.z
        ):
            self._notify_command_result(
                CommandResult.rejected("workspace_rejected", "sample outside workspace")
            )
            return

        result: CommandResult | None = None
        with self._lock:
            if self._shutdown:
                return
            sequence_id = sample.input_sequence_id
            if self._blocked_sequence_id == sequence_id:
                return
            if (
                self._latest_sequence_id is not None
                and sequence_id < self._latest_sequence_id
            ):
                return
            if self._reference.sequence_id != sequence_id:
                if not self._start_sequence_locked(sequence_id, sample.pose.timestamp):
                    result = CommandResult.rejected(
                        "sequence_rejected",
                        "fresh enabled robot feedback and MoveIt Servo are required",
                    )
                else:
                    self._latest_sequence_id = sequence_id
            if result is None:
                try:
                    rebuilt = self._reference.append(sample)
                    if rebuilt:
                        self._logger.debug(
                            "Cartesian future rebuilt for %s",
                            self._reference.last_rebuild_reason,
                        )
                except (RuntimeError, ValueError) as exc:
                    self._fault_sequence_locked(sequence_id)
                    result = CommandResult.rejected("invalid_target_sample", str(exc))
        if result is not None:
            self._notify_command_result(result)

    def _start_sequence_locked(self, sequence_id: int, source_time: float) -> bool:
        state = self._latest_state
        if not self._execution_ready_locked() or state is None or state.actual_pose is None:
            self._latest_sequence_id = sequence_id
            self._blocked_sequence_id = sequence_id
            self._reference.stop()
            self._request_servo_pause_locked(True)
            return False
        start_pose = self._reference.current_reference or state.actual_pose
        self._reference.start_sequence(sequence_id, start_pose, source_time)
        self._blocked_sequence_id = None
        self._last_catch_up = False
        self._last_reference_tick = time.monotonic()
        self._request_servo_pause_locked(False)
        self._logger.info(
            "started Cartesian input sequence %d from the current reference",
            sequence_id,
        )
        return True

    def _control_tick(self) -> None:
        result: CommandResult | None = None
        with self._lock:
            if self._shutdown or self._reference.sequence_id is None:
                return
            sequence_id = self._reference.sequence_id
            state = self._latest_state
            if (
                not self._execution_ready_locked()
                or state is None
                or state.actual_pose is None
            ):
                self._fault_sequence_locked(sequence_id)
                result = CommandResult.rejected(
                    "execution_stopped",
                    "real robot feedback or MoveIt Servo command endpoint was lost",
                )
            else:
                now = time.monotonic()
                elapsed = (
                    now - self._last_reference_tick
                    if self._last_reference_tick > 0.0
                    else self._reference.reference_period
                )
                self._last_reference_tick = now
                try:
                    reference = self._reference.advance(state.actual_pose, elapsed)
                    catch_up = self._reference.catch_up
                    if catch_up != self._last_catch_up:
                        self._last_catch_up = catch_up
                        self._logger.debug(
                            "Cartesian catch-up mode %s at %.3f s delay",
                            "entered" if catch_up else "left",
                            self._reference.buffer_delay,
                        )
                    if self._reference.last_rebuild_reason == "stale":
                        self._logger.debug(
                            "discarded stale Cartesian future and reconnected to newest target"
                        )
                    if reference is not None and self._servo_pose_publisher is not None:
                        workspace = self.descriptor.workspace
                        if workspace is not None and not workspace.contains(
                            reference.x, reference.y, reference.z
                        ):
                            raise RuntimeError(
                                "interpolated Cartesian reference left the configured workspace"
                            )
                        self._servo_pose_publisher.publish(
                            pose_to_message(
                                reference, self._node, self._modules["PoseStamped"]
                            )
                        )
                except Exception as exc:
                    self._logger.exception("could not publish Cartesian Servo reference")
                    self._fault_sequence_locked(sequence_id)
                    result = CommandResult.rejected("command_failed", str(exc))
        if result is not None:
            self._notify_command_result(result)

    def _execution_ready_locked(self) -> bool:
        state = self._latest_state
        publisher = self._servo_pose_publisher
        return bool(
            state is not None
            and state.connected
            and state.enabled
            and state.actual_pose is not None
            and self._fresh_joint_locked() is not None
            and self._servo_pose_mode_ready
            and self._tcp_frame_valid
            and publisher is not None
            and (
                not bool(self._settings["require_command_subscriber"])
                or publisher.get_subscription_count() >= 1
            )
        )

    def _fault_sequence_locked(self, sequence_id: int) -> None:
        self._reference.stop()
        self._blocked_sequence_id = sequence_id
        self._latest_sequence_id = sequence_id
        self._last_catch_up = False
        self._last_reference_tick = 0.0
        self._request_servo_pause_locked(True)

    def _fresh_joint_locked(self) -> JointSample | None:
        if (
            self._latest_joint is None
            or self._joint_received_monotonic <= 0.0
            or time.monotonic() - self._joint_received_monotonic
            > float(self._settings["joint_state_timeout_s"])
        ):
            return None
        return self._latest_joint

    def _request_servo_pause_locked(self, paused: bool) -> None:
        client = self._servo_pause_client
        if client is None or not client.service_is_ready():
            self._servo_paused = bool(paused)
            return
        request = self._modules["SetBool"].Request()
        request.data = bool(paused)
        try:
            future = client.call_async(request)
            future.add_done_callback(self._log_service_result("Servo pause"))
            self._servo_paused = bool(paused)
        except Exception:
            self._logger.exception("could not request MoveIt Servo pause state")

    def hold(self) -> CommandResult:
        with self._lock:
            joint = self._fresh_joint_locked()
            self._reference.stop()
            self._blocked_sequence_id = None
            self._last_catch_up = False
            self._last_reference_tick = 0.0
            self._request_servo_pause_locked(True)
            if joint is None or self._node is None:
                return CommandResult.rejected(
                    "robot_unavailable", "no fresh live feedback for hold"
                )
        return CommandResult.accepted_result(
            "hold_requested", "MoveIt Servo paused and pending references cleared"
        )

    def set_speed_scale(self, scale: float) -> CommandResult:
        if not math.isfinite(scale) or not 0.0 < scale <= 1.0:
            return CommandResult.rejected(
                "invalid_speed_scale", "scale must be in (0, 1]"
            )
        client = self._speed_client
        if client is None or not client.service_is_ready():
            return CommandResult.rejected(
                "speed_scale_unavailable", str(self._settings["speed_slider_service"])
            )
        request = self._modules["SetSpeedSliderFraction"].Request()
        request.speed_slider_fraction = float(scale)
        future = client.call_async(request)
        future.add_done_callback(self._log_service_result("speed scale"))
        return CommandResult.accepted_result("speed_scale_requested", f"{scale:.0%}")

    def close_gripper(self) -> CommandResult:
        return self._command_gripper(target_open=False)

    def open_gripper(self) -> CommandResult:
        return self._command_gripper(target_open=True)

    def _command_gripper(self, *, target_open: bool) -> CommandResult:
        with self._lock:
            if self._gripper_command_pending:
                return CommandResult.rejected(
                    "gripper_busy", "the previous gripper command is still running"
                )
            client = (
                self._gripper_open_client
                if target_open
                else self._gripper_close_client
            )
            service_name = str(
                self._settings[
                    "gripper_open_service"
                    if target_open
                    else "gripper_close_service"
                ]
            )
            if client is None or not client.service_is_ready():
                return CommandResult.rejected("gripper_unavailable", service_name)
            self._gripper_command_pending = True
        try:
            future = client.call_async(self._modules["Trigger"].Request())
            future.add_done_callback(
                lambda completed: self._on_gripper_command_done(
                    completed, target_open=target_open
                )
            )
        except Exception as exc:
            with self._lock:
                self._gripper_command_pending = False
            return CommandResult.rejected("gripper_request_failed", str(exc))
        motion = "open" if target_open else "close"
        return CommandResult.accepted_result(
            f"gripper_{motion}_requested", service_name
        )

    def _on_gripper_command_done(self, future: Any, *, target_open: bool) -> None:
        motion = "open" if target_open else "close"
        try:
            response = future.result()
            if response is None or not bool(response.success):
                message = "no response" if response is None else str(response.message)
                result = CommandResult.rejected(
                    f"gripper_{motion}_failed", message
                )
            else:
                completed_status = "gripper_opened" if target_open else "gripper_closed"
                result = CommandResult.accepted_result(
                    completed_status, str(response.message)
                )
        except Exception as exc:
            result = CommandResult.rejected(f"gripper_{motion}_failed", str(exc))
        finally:
            with self._lock:
                self._gripper_command_pending = False
        self._notify_command_result(result)

    def _on_joint_state(self, message: Any) -> None:
        names = tuple(joint.name for joint in self.descriptor.joints)
        sample = joint_sample_from_message(message, names)
        if sample is None:
            return
        with self._lock:
            self._latest_joint = sample
            self._joint_received_monotonic = time.monotonic()
            callbacks = tuple(self._joint_callbacks)
        if self._recorder is not None:
            self._recorder.update_joints(
                sample.names, sample.positions, source_timestamp_s=sample.timestamp,
            )
        for callback in callbacks:
            self._safe_callback(callback, sample)

    def _on_gripper_state(self, message: Any) -> None:
        if self._recorder is not None:
            self._recorder.update_gripper(float(message.data))

    def _on_program_running(self, message: Any) -> None:
        with self._lock:
            self._program_running = bool(message.data)

    def _on_tcp_frame_valid(self, message: Any) -> None:
        result: CommandResult | None = None
        with self._lock:
            self._tcp_frame_valid = bool(message.data)
            if not self._tcp_frame_valid and self._reference.sequence_id is not None:
                sequence_id = self._reference.sequence_id
                self._fault_sequence_locked(sequence_id)
                result = CommandResult.rejected(
                    "tcp_frame_invalid",
                    "EZGripper TCP guard became invalid; Servo was paused",
                )
        if result is not None:
            self._notify_command_result(result)

    def _on_servo_status(self, message: Any) -> None:
        code = int(message.code)
        with self._lock:
            previous = self._last_servo_status_code
            self._last_servo_status_code = code
            joint = self._latest_joint
            joint_received = self._joint_received_monotonic
        if code != previous and code != 0:
            self._logger.warning("MoveIt Servo status %d: %s", code, message.message)
            if code in (1, 2, 3):
                age = time.monotonic() - joint_received if joint_received > 0.0 else math.inf
                if joint is not None and age <= float(self._settings["joint_state_timeout_s"]):
                    angles = ", ".join(
                        f"{name}={math.degrees(value):.2f}"
                        for name, value in zip(joint.names, joint.positions, strict=True)
                    )
                    self._logger.warning(
                        "Servo singularity diagnostic: joint_angles_deg=[%s], feedback_age_s=%.3f",
                        angles,
                        age,
                    )
                else:
                    self._logger.warning(
                        "Servo singularity diagnostic: no fresh joint feedback (age_s=%.3f)", age
                    )
                if code == 2:
                    self._logger.warning(
                        "Servo Jacobian singularity hard stop. Hold/reset the Cartesian target "
                        "before changing robot posture; increasing IK timeout does not remove this limit."
                    )

    def _update_robot_state(self) -> None:
        now_monotonic = time.monotonic()
        now_wall = time.time()
        with self._lock:
            joint_fresh = (
                self._joint_received_monotonic > 0.0
                and now_monotonic - self._joint_received_monotonic
                <= float(self._settings["joint_state_timeout_s"])
            )
            joint = self._latest_joint
            program_running = self._program_running
            previous_connected = self._connected
            previous_state = self._latest_state
            joint_age = (
                now_monotonic - self._joint_received_monotonic
                if self._joint_received_monotonic > 0.0 else math.inf
            )
        pose: Pose3D | None = None
        tf_detail = "not checked (joint feedback unavailable)"
        if joint_fresh and self._tf_buffer is not None:
            try:
                transform = self._tf_buffer.lookup_transform(
                    self.descriptor.base_frame,
                    self.descriptor.tool_frame,
                    self._modules["Time"](),
                )
                tf_age = self._node.get_clock().now().nanoseconds * 1e-9 - message_timestamp(transform)
                tf_detail = f"age={tf_age:.3f}s"
                if 0.0 <= tf_age <= float(self._settings["joint_state_timeout_s"]):
                    pose = pose_from_transform(transform, self.descriptor.base_frame, now_wall)
            except Exception as exc:
                tf_detail = str(exc)
        moving = False
        if joint is not None and joint.velocities is not None:
            moving = any(abs(value) > 1e-3 for value in joint.velocities)
        connected = bool(joint_fresh and pose is not None)
        state = RobotState(
            actual_pose=pose,
            connected=connected,
            enabled=bool(connected and program_running),
            moving=moving,
            timestamp=now_wall,
        )
        with self._lock:
            self._latest_state = state
            self._connected = connected
            state_callbacks = tuple(self._state_callbacks)
            connection_callbacks = tuple(self._connection_callbacks)
        if previous_state is not None and previous_state.enabled and not state.enabled:
            self._logger.warning(
                "UR feedback lost: joint_age=%.3fs (limit=%.3fs), TCP TF=%s, "
                "program_running=%s",
                joint_age, float(self._settings["joint_state_timeout_s"]),
                tf_detail, program_running,
            )
        for callback in state_callbacks:
            self._safe_callback(callback, state)
        if connected != previous_connected:
            for callback in connection_callbacks:
                self._safe_callback(callback, connected)

    def _log_service_result(self, operation: str) -> Callable[[Any], None]:
        def completed(future: Any) -> None:
            try:
                response = future.result()
                if response is None or not bool(response.success):
                    message = (
                        "" if response is None else str(getattr(response, "message", ""))
                    )
                    self._logger.error("%s request rejected: %s", operation, message)
            except Exception:
                self._logger.exception("%s request failed", operation)

        return completed

    def _notify_command_result(self, result: CommandResult) -> None:
        with self._lock:
            callbacks = tuple(self._command_callbacks)
        for callback in callbacks:
            self._safe_callback(callback, result)

    def _safe_callback(self, callback: Callable[[Any], None], value: Any) -> None:
        try:
            callback(value)
        except Exception:
            self._logger.exception("robot adapter callback failed")


class UrRos2Backend:
    def __init__(self, descriptor: RobotDescriptor, settings: Mapping[str, Any]) -> None:
        self._runtime = UrRos2Runtime(descriptor, settings)
        self.state_port = UrRobotStateAdapter(self._runtime)
        self.command_port = UrRobotCommandAdapter(self._runtime)

    def spin(self, stop_event: threading.Event) -> None:
        self._runtime.spin(stop_event)


def create_ur_ros2_backend(
    descriptor: RobotDescriptor, settings: Mapping[str, Any]
) -> UrRos2Backend:
    return UrRos2Backend(descriptor, settings)


def _validate_ur_settings(
    descriptor: RobotDescriptor, settings: Mapping[str, Any]
) -> dict[str, Any]:
    result = dict(settings)
    result.setdefault("node_name", "multiview_teleop_ur3e")
    result.setdefault("tcp_frame_valid_topic", "/ezgripper/tcp_frame_valid")
    string_keys = {
        "node_name",
        "input_target_topic",
        "servo_pose_topic",
        "servo_node",
        "joint_state_topic",
        "robot_program_running_topic",
        "speed_slider_service",
        "gripper_open_service",
        "gripper_close_service",
        "tcp_frame_valid_topic",
        "base_frame",
        "tip_link",
    }
    for key in string_keys:
        value = result.get(key)
        if not isinstance(value, str) or not value.strip():
            raise ConfigurationError(f"UR ROS 2 setting {key!r} must be a string")
        result[key] = value.strip()
    if result["base_frame"] != descriptor.base_frame:
        raise ConfigurationError("Cartesian base_frame does not match robot descriptor")
    if result["tip_link"] != descriptor.tool_frame:
        raise ConfigurationError("Cartesian tip_link does not match robot descriptor")

    positive_keys = {
        "input_sample_hz",
        "reference_rate",
        "pose_update_hz",
        "target_buffer_delay",
        "catchup_enter_delay",
        "catchup_exit_delay",
        "maximum_command_age",
        "max_position_lead",
        "max_orientation_lead",
        "catchup_rate",
        "joint_state_timeout_s",
    }
    for key in positive_keys:
        try:
            value = float(result[key])
        except (KeyError, TypeError, ValueError) as exc:
            raise ConfigurationError(f"UR ROS 2 setting {key!r} must be positive") from exc
        if not math.isfinite(value) or value <= 0.0:
            raise ConfigurationError(f"UR ROS 2 setting {key!r} must be positive")
        result[key] = value
    window_size = result.get("rolling_window_size")
    if isinstance(window_size, bool) or not isinstance(window_size, int) or window_size < 2:
        raise ConfigurationError("rolling_window_size must be an integer of at least two")
    if result["catchup_exit_delay"] >= result["catchup_enter_delay"]:
        raise ConfigurationError(
            "catchup_exit_delay must be lower than catchup_enter_delay"
        )
    if result["target_buffer_delay"] > result["catchup_enter_delay"]:
        raise ConfigurationError(
            "target_buffer_delay must not exceed catchup_enter_delay"
        )
    if result["maximum_command_age"] <= result["catchup_enter_delay"]:
        raise ConfigurationError(
            "maximum_command_age must exceed catchup_enter_delay"
        )
    if result["catchup_rate"] < 1.0:
        raise ConfigurationError("catchup_rate must be at least 1.0")
    require_subscriber = result.get("require_command_subscriber")
    if not isinstance(require_subscriber, bool):
        raise ConfigurationError("require_command_subscriber must be boolean")
    return result


def _set_time_message(message: Any, seconds: float) -> None:
    whole_seconds = math.floor(seconds)
    nanoseconds = int(round((float(seconds) - whole_seconds) * 1_000_000_000))
    if nanoseconds == 1_000_000_000:
        whole_seconds += 1
        nanoseconds = 0
    message.sec = int(whole_seconds)
    message.nanosec = nanoseconds


def _load_ros_modules() -> dict[str, Any]:
    try:
        import rclpy
        from geometry_msgs.msg import PoseStamped
        from moveit_msgs.msg import ServoStatus
        from moveit_msgs.srv import ServoCommandType
        from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
        from rclpy.executors import (
            ExternalShutdownException,
            MultiThreadedExecutor,
            SingleThreadedExecutor,
        )
        from rclpy.qos import (
            DurabilityPolicy,
            QoSProfile,
            ReliabilityPolicy,
            qos_profile_sensor_data,
        )
        from rclpy.time import Time
        from sensor_msgs.msg import JointState
        from std_msgs.msg import Bool, Float64
        from std_srvs.srv import SetBool, Trigger
        from teleop_fps_interfaces.msg import CartesianTarget
        from tf2_ros import Buffer, TransformListener
        from ur_msgs.srv import SetSpeedSliderFraction
    except ModuleNotFoundError as exc:
        raise RuntimeError(
            "ROS 2 UR dependencies are unavailable; activate teleop_fps_py312 and "
            "source ROS 2 Jazzy plus the workspace. "
            f"Missing module: {exc.name}"
        ) from exc
    return {
        "rclpy": rclpy,
        "PoseStamped": PoseStamped,
        "ServoStatus": ServoStatus,
        "ServoCommandType": ServoCommandType,
        "MultiThreadedExecutor": MultiThreadedExecutor,
        "SingleThreadedExecutor": SingleThreadedExecutor,
        "ExternalShutdownException": ExternalShutdownException,
        "MutuallyExclusiveCallbackGroup": MutuallyExclusiveCallbackGroup,
        "DurabilityPolicy": DurabilityPolicy,
        "QoSProfile": QoSProfile,
        "ReliabilityPolicy": ReliabilityPolicy,
        "qos_profile_sensor_data": qos_profile_sensor_data,
        "Time": Time,
        "JointState": JointState,
        "Bool": Bool,
        "Float64": Float64,
        "SetBool": SetBool,
        "Trigger": Trigger,
        "CartesianTarget": CartesianTarget,
        "Buffer": Buffer,
        "TransformListener": TransformListener,
        "SetSpeedSliderFraction": SetSpeedSliderFraction,
    }
