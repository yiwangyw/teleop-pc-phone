from __future__ import annotations

import math
import re
import sys
import time
from collections.abc import Callable
from typing import Any

import rclpy
from control_msgs.action import GripperCommand
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.logging import get_logger
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64
from std_srvs.srv import Trigger

from .hardware import EZGripperHardware, GripperNotCalibratedError
from .settings import EZGripperSettings


_DYNAMIXEL_ERROR_PATTERN = re.compile(r"Dynamixel error:\s*(\d+)")
_DYNAMIXEL_ERROR_FLAGS = {
    0: "input voltage",
    1: "angle limit",
    2: "over-temperature",
    3: "command range",
    4: "packet checksum",
    5: "overload",
    6: "invalid instruction",
}


def describe_hardware_error(exc: Exception) -> str:
    """Add actionable meaning to libezgripper's numeric Protocol 1.0 error."""

    message = str(exc)
    match = _DYNAMIXEL_ERROR_PATTERN.search(message)
    if match is None:
        return message
    value = int(match.group(1))
    flags = [
        description
        for bit, description in _DYNAMIXEL_ERROR_FLAGS.items()
        if value & (1 << bit)
    ]
    if not flags:
        return message
    detail = ", ".join(flags)
    if value & (1 << 2):
        detail += "; power off and cool for at least 20 minutes before recalibrating"
    return f"{message} ({detail})"


class EZGripperNode(Node):
    """Expose one EZGripper as ROS services and a standard gripper action."""

    def __init__(
        self,
        *,
        hardware_factory: Callable[[EZGripperSettings], Any] = EZGripperHardware,
    ) -> None:
        super().__init__("ezgripper")
        self._declare_parameters()
        self._settings = self._read_settings()
        self._callback_group = ReentrantCallbackGroup()
        self._last_state_error: str | None = None
        self._last_state_error_time = 0.0
        self.get_logger().info(
            f"connecting to local device {self._settings.port} at "
            f"{self._settings.baudrate} baud for servo IDs "
            f"{list(self._settings.servo_ids)}"
        )
        self._hardware = hardware_factory(self._settings)
        self._position_percent_publisher = self.create_publisher(
            Float64, "~/position_percent", 10
        )
        self._joint_state_publisher = self.create_publisher(
            JointState, "~/joint_state", 10
        )
        self._calibrate_service = self.create_service(
            Trigger,
            "~/calibrate",
            self._calibrate,
            callback_group=self._callback_group,
        )
        self._open_service = self.create_service(
            Trigger,
            "~/open",
            self._open,
            callback_group=self._callback_group,
        )
        self._close_service = self.create_service(
            Trigger,
            "~/close",
            self._close,
            callback_group=self._callback_group,
        )
        self._release_service = self.create_service(
            Trigger,
            "~/release",
            self._release,
            callback_group=self._callback_group,
        )
        self._action_server = ActionServer(
            self,
            GripperCommand,
            "~/gripper_cmd",
            execute_callback=self._execute_command,
            goal_callback=self._goal_callback,
            cancel_callback=self._cancel_callback,
            callback_group=self._callback_group,
        )
        state_publish_hz = float(self.get_parameter("state_publish_hz").value)
        if not math.isfinite(state_publish_hz) or state_publish_hz <= 0.0:
            raise ValueError("state_publish_hz must be positive")
        self._state_timer = self.create_timer(
            1.0 / state_publish_hz,
            self._publish_state,
            callback_group=self._callback_group,
        )
        if bool(self.get_parameter("calibrate_on_start").value):
            self.get_logger().warning(
                "calibrate_on_start is enabled: the gripper will physically close now"
            )
            self._hardware.calibrate()
        else:
            self.get_logger().warning(
                "connected but not calibrated; clear the gripper and call "
                "/ezgripper/calibrate before commanding motion"
            )

    def destroy_node(self) -> None:
        self._action_server.destroy()
        super().destroy_node()

    def _declare_parameters(self) -> None:
        self.declare_parameter("port", "/dev/ttyUSB0")
        self.declare_parameter("baudrate", 57_600)
        self.declare_parameter("servo_ids", [1])
        self.declare_parameter("gripper_name", "ezgripper")
        self.declare_parameter("default_effort_percent", 50.0)
        self.declare_parameter("motion_speed_percent_per_s", 25.0)
        self.declare_parameter("open_position_percent", 100.0)
        self.declare_parameter("close_position_percent", 0.0)
        self.declare_parameter("max_width_m", 0.145)
        self.declare_parameter("rated_force_newtons", 35.0)
        self.declare_parameter("position_tolerance_percent", 2.0)
        self.declare_parameter("state_publish_hz", 5.0)
        self.declare_parameter("calibrate_on_start", False)

    def _read_settings(self) -> EZGripperSettings:
        return EZGripperSettings(
            port=str(self.get_parameter("port").value),
            baudrate=int(self.get_parameter("baudrate").value),
            servo_ids=tuple(
                int(value) for value in self.get_parameter("servo_ids").value
            ),
            gripper_name=str(self.get_parameter("gripper_name").value),
            default_effort_percent=float(
                self.get_parameter("default_effort_percent").value
            ),
            motion_speed_percent_per_s=float(
                self.get_parameter("motion_speed_percent_per_s").value
            ),
            open_position_percent=float(
                self.get_parameter("open_position_percent").value
            ),
            close_position_percent=float(
                self.get_parameter("close_position_percent").value
            ),
            max_width_m=float(self.get_parameter("max_width_m").value),
            rated_force_newtons=float(
                self.get_parameter("rated_force_newtons").value
            ),
            position_tolerance_percent=float(
                self.get_parameter("position_tolerance_percent").value
            ),
        )

    def _calibrate(
        self, _request: Trigger.Request, response: Trigger.Response
    ) -> Trigger.Response:
        self.get_logger().warning("calibration requested; the gripper will close")
        try:
            self._hardware.calibrate()
        except Exception as exc:
            response.success = False
            response.message = f"calibration failed: {describe_hardware_error(exc)}"
            self.get_logger().error(response.message)
            return response
        response.success = True
        response.message = "EZGripper calibration complete"
        self.get_logger().info(response.message)
        return response

    def _open(
        self, _request: Trigger.Request, response: Trigger.Response
    ) -> Trigger.Response:
        return self._run_service_motion("open", self._hardware.open, response)

    def _close(
        self, _request: Trigger.Request, response: Trigger.Response
    ) -> Trigger.Response:
        return self._run_service_motion("close", self._hardware.close, response)

    def _release(
        self, _request: Trigger.Request, response: Trigger.Response
    ) -> Trigger.Response:
        self.get_logger().warning(
            "torque release requested; a held object may be dropped"
        )
        try:
            self._hardware.release()
        except Exception as exc:
            response.success = False
            response.message = f"release failed: {describe_hardware_error(exc)}"
            self.get_logger().error(response.message)
            return response
        response.success = True
        response.message = "EZGripper torque released; recalibration is required"
        self.get_logger().info(response.message)
        return response

    def _run_service_motion(
        self,
        name: str,
        command: Callable[[], float],
        response: Trigger.Response,
    ) -> Trigger.Response:
        try:
            position = command()
        except Exception as exc:
            response.success = False
            response.message = f"{name} failed: {describe_hardware_error(exc)}"
            self.get_logger().error(response.message)
            return response
        target = (
            self._settings.open_position_percent
            if name == "open"
            else self._settings.close_position_percent
        )
        reached = abs(position - target) <= self._settings.position_tolerance_percent
        response.success = reached or name == "close"
        if reached:
            response.message = f"{name} complete at {position:.1f}%"
            self.get_logger().info(response.message)
        elif name == "close":
            response.message = (
                f"close stopped at {position:.1f}% before target {target:.1f}%; "
                "possible object contact"
            )
            self.get_logger().info(response.message)
        else:
            response.message = (
                f"open failed: stopped at {position:.1f}%, target {target:.1f}%; "
                "check the gripper for obstruction or a drive fault"
            )
            self.get_logger().error(response.message)
        return response

    def _goal_callback(self, goal_request: GripperCommand.Goal) -> GoalResponse:
        if not self._hardware.calibrated:
            self.get_logger().warning("rejecting gripper goal before calibration")
            return GoalResponse.REJECT
        try:
            native_position = self._settings.native_position_from_gap(
                float(goal_request.command.position)
            )
            native_effort = self._settings.effort_percent_from_newtons(
                float(goal_request.command.max_effort)
            )
            self._settings.validate_native_command(native_position, native_effort)
        except ValueError as exc:
            self.get_logger().warning(f"rejecting invalid gripper goal: {exc}")
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    @staticmethod
    def _cancel_callback(_goal_handle: Any) -> CancelResponse:
        # libezgripper issues blocking register commands and has no safe motion cancel API.
        return CancelResponse.REJECT

    def _execute_command(self, goal_handle: Any) -> GripperCommand.Result:
        target_gap_m = float(goal_handle.request.command.position)
        requested_effort_n = float(goal_handle.request.command.max_effort)
        native_position = self._settings.native_position_from_gap(target_gap_m)
        native_effort = self._settings.effort_percent_from_newtons(requested_effort_n)
        result = GripperCommand.Result()
        try:
            actual_native = self._hardware.move(native_position, native_effort)
        except Exception as exc:
            goal_handle.abort()
            result.position = math.nan
            result.effort = self._settings.newtons_from_effort_percent(native_effort)
            result.stalled = False
            result.reached_goal = False
            self.get_logger().error(
                f"gripper command failed: {describe_hardware_error(exc)}"
            )
            return result

        actual_gap_m = self._settings.gap_from_native_position(actual_native)
        effort_n = self._settings.newtons_from_effort_percent(native_effort)
        reached = (
            abs(actual_native - native_position)
            <= self._settings.position_tolerance_percent
        )
        feedback = GripperCommand.Feedback()
        feedback.position = actual_gap_m
        feedback.effort = effort_n
        feedback.stalled = not reached
        feedback.reached_goal = reached
        goal_handle.publish_feedback(feedback)
        result.position = actual_gap_m
        result.effort = effort_n
        result.stalled = not reached
        result.reached_goal = reached
        # A non-target stop normally means the fingers contacted an object.
        # That is a successful grasp with ``stalled=true`` in GripperCommand.
        goal_handle.succeed()
        return result

    def _publish_state(self) -> None:
        if not self._hardware.calibrated:
            return
        try:
            position_percent = self._hardware.position_percent()
            gap_m = self._settings.gap_from_native_position(position_percent)
        except (GripperNotCalibratedError, ValueError):
            return
        except Exception as exc:
            detail = describe_hardware_error(exc)
            now = time.monotonic()
            if detail != self._last_state_error or now - self._last_state_error_time >= 5.0:
                self.get_logger().error(f"failed to read EZGripper state: {detail}")
                self._last_state_error = detail
                self._last_state_error_time = now
            return
        if self._last_state_error is not None:
            self.get_logger().info("EZGripper state communication recovered")
            self._last_state_error = None
        percentage_message = Float64()
        percentage_message.data = position_percent
        self._position_percent_publisher.publish(percentage_message)
        joint_state = JointState()
        joint_state.header.stamp = self.get_clock().now().to_msg()
        joint_state.name = ["ezgripper_gap"]
        joint_state.position = [gap_m]
        self._joint_state_publisher.publish(joint_state)


def main(args: list[str] | None = None) -> int:
    rclpy.init(args=args)
    node: EZGripperNode | None = None
    executor = MultiThreadedExecutor(num_threads=2)
    try:
        node = EZGripperNode()
        executor.add_node(node)
        executor.spin()
    except KeyboardInterrupt:
        pass
    except Exception as exc:
        get_logger("ezgripper").error(f"startup failed: {exc}")
        return 1
    finally:
        executor.shutdown()
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
