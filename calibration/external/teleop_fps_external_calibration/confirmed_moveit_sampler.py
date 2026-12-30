"""Plan confirmed UR3e calibration motions and trigger easy_handeye2 samples."""

from __future__ import annotations

import argparse
import math
import sys
import time
from collections.abc import Callable

from controller_manager_msgs.srv import ListControllers
from easy_handeye2_msgs.srv import TakeSample
from geometry_msgs.msg import Pose
from moveit_msgs.action import ExecuteTrajectory, MoveGroup
from moveit_msgs.msg import (
    Constraints,
    MoveItErrorCodes,
    OrientationConstraint,
    PositionConstraint,
)
import rclpy
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    QoSProfile,
    ReliabilityPolicy,
    qos_profile_sensor_data,
)
from rclpy.time import Time
from sensor_msgs.msg import JointState
from shape_msgs.msg import SolidPrimitive
from std_msgs.msg import Bool
from std_srvs.srv import Trigger
import tf2_ros

from .geometry import OrientationTarget, calibration_orientation_targets


class CalibrationError(RuntimeError):
    """Raised when a calibration precondition or operation fails safely."""


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description=(
            "Plan 13 orientation-only UR3e calibration poses. Motion and sampling "
            "each require a separate typed confirmation. The default is a "
            "planning-only dry run."
        )
    )
    parser.add_argument(
        "--execute",
        action="store_true",
        help="permit confirmed physical motion and easy_handeye sample collection",
    )
    parser.add_argument(
        "--return-to-start",
        action="store_true",
        help="offer one separately confirmed return to the initial pose at the end",
    )
    return parser


def _duration_seconds(duration) -> float:
    return float(duration.sec) + float(duration.nanosec) / 1_000_000_000.0


class ConfirmedMoveItSampler(Node):
    def __init__(self, *, execute: bool, return_to_start: bool) -> None:
        super().__init__("confirmed_moveit_sampler")
        self.execute_enabled = execute
        self.return_to_start = return_to_start

        defaults = {
            "base_frame": "base",
            "effector_frame": "ezgripper_tcp",
            "tcp_frame_valid_topic": "/ezgripper/tcp_frame_valid",
            "planning_group": "ur_manipulator",
            "move_group_action": "/move_action",
            "execute_action": "/execute_trajectory",
            "controller_manager_service": "/controller_manager/list_controllers",
            "required_controller": "scaled_joint_trajectory_controller",
            "robot_program_topic": "/io_and_status_controller/robot_program_running",
            "tracker_health_service": "/external_calibration/tracker_ready",
            "take_sample_service": "/easy_handeye2/calibration/take_sample",
            "get_samples_service": "/easy_handeye2/calibration/get_sample_list",
            "angular_offsets_deg": [15.0, 30.0],
            "velocity_scaling": 0.05,
            "acceleration_scaling": 0.05,
            "planning_time_s": 10.0,
            "planning_attempts": 5,
            "position_tolerance_m": 0.002,
            "orientation_tolerance_rad": 0.02,
            "settle_time_s": 1.5,
            "maximum_joint_velocity_rad_s": 0.01,
            "joint_goal_tolerance_rad": 0.02,
            "feedback_timeout_s": 10.0,
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value)

        self.base_frame = str(self.get_parameter("base_frame").value)
        self.effector_frame = str(self.get_parameter("effector_frame").value)
        self.planning_group = str(self.get_parameter("planning_group").value)
        self.required_controller = str(
            self.get_parameter("required_controller").value
        )
        self.angular_offsets_deg = tuple(
            float(value) for value in self.get_parameter("angular_offsets_deg").value
        )
        self.velocity_scaling = float(self.get_parameter("velocity_scaling").value)
        self.acceleration_scaling = float(
            self.get_parameter("acceleration_scaling").value
        )
        self.planning_time_s = float(self.get_parameter("planning_time_s").value)
        self.planning_attempts = int(self.get_parameter("planning_attempts").value)
        self.position_tolerance_m = float(
            self.get_parameter("position_tolerance_m").value
        )
        self.orientation_tolerance_rad = float(
            self.get_parameter("orientation_tolerance_rad").value
        )
        self.settle_time_s = float(self.get_parameter("settle_time_s").value)
        self.max_joint_velocity = float(
            self.get_parameter("maximum_joint_velocity_rad_s").value
        )
        self.joint_goal_tolerance = float(
            self.get_parameter("joint_goal_tolerance_rad").value
        )
        self.timeout_s = float(self.get_parameter("feedback_timeout_s").value)
        self._validate_parameters()

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.move_group_client = ActionClient(
            self,
            MoveGroup,
            str(self.get_parameter("move_group_action").value),
        )
        self.execute_client = ActionClient(
            self,
            ExecuteTrajectory,
            str(self.get_parameter("execute_action").value),
        )
        self.controller_client = self.create_client(
            ListControllers,
            str(self.get_parameter("controller_manager_service").value),
        )
        self.tracker_client = self.create_client(
            Trigger,
            str(self.get_parameter("tracker_health_service").value),
        )
        self.take_sample_client = self.create_client(
            TakeSample,
            str(self.get_parameter("take_sample_service").value),
        )
        self.get_samples_client = self.create_client(
            TakeSample,
            str(self.get_parameter("get_samples_service").value),
        )
        self.joint_subscription = self.create_subscription(
            JointState,
            "/joint_states",
            self._on_joint_state,
            qos_profile_sensor_data,
        )
        program_state_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.program_subscription = self.create_subscription(
            Bool,
            str(self.get_parameter("robot_program_topic").value),
            self._on_robot_program,
            program_state_qos,
        )
        self.tcp_guard_subscription = self.create_subscription(
            Bool,
            str(self.get_parameter("tcp_frame_valid_topic").value),
            self._on_tcp_frame_valid,
            program_state_qos,
        )
        self.joint_positions: dict[str, float] = {}
        self.last_joint_feedback = 0.0
        self.observed_joint_velocity = math.inf
        self.robot_program_running: bool | None = None
        self.tcp_frame_valid: bool | None = None
        self.active_goal_handle = None

    def _validate_parameters(self) -> None:
        if len(self.angular_offsets_deg) != 2 or any(
            not math.isfinite(value) or value <= 0.0
            for value in self.angular_offsets_deg
        ):
            raise ValueError("angular_offsets_deg must contain two positive values")
        for name, value in (
            ("velocity_scaling", self.velocity_scaling),
            ("acceleration_scaling", self.acceleration_scaling),
        ):
            if not 0.0 < value <= 0.1:
                raise ValueError(f"{name} must be greater than 0 and at most 0.1")
        for name, value in (
            ("planning_time_s", self.planning_time_s),
            ("position_tolerance_m", self.position_tolerance_m),
            ("orientation_tolerance_rad", self.orientation_tolerance_rad),
            ("settle_time_s", self.settle_time_s),
            ("maximum_joint_velocity_rad_s", self.max_joint_velocity),
            ("joint_goal_tolerance_rad", self.joint_goal_tolerance),
            ("feedback_timeout_s", self.timeout_s),
        ):
            if not math.isfinite(value) or value <= 0.0:
                raise ValueError(f"{name} must be finite and positive")
        if self.planning_attempts <= 0:
            raise ValueError("planning_attempts must be positive")

    def _on_joint_state(self, message: JointState) -> None:
        if len(message.name) != len(message.position):
            return
        now = time.monotonic()
        new_positions = dict(zip(message.name, message.position, strict=True))
        if message.velocity and len(message.velocity) == len(message.name):
            self.observed_joint_velocity = max(abs(value) for value in message.velocity)
        elif self.joint_positions and self.last_joint_feedback > 0.0:
            elapsed = now - self.last_joint_feedback
            common_names = self.joint_positions.keys() & new_positions.keys()
            if elapsed > 1e-4 and common_names:
                self.observed_joint_velocity = max(
                    abs(new_positions[name] - self.joint_positions[name]) / elapsed
                    for name in common_names
                )
        self.joint_positions = new_positions
        self.last_joint_feedback = now

    def _on_robot_program(self, message: Bool) -> None:
        self.robot_program_running = bool(message.data)

    def _on_tcp_frame_valid(self, message: Bool) -> None:
        self.tcp_frame_valid = bool(message.data)
        if not self.tcp_frame_valid and self.active_goal_handle is not None:
            self.get_logger().error(
                "EZGripper TCP guard became invalid; canceling the active MoveIt goal"
            )
            self.active_goal_handle.cancel_goal_async()

    def _spin_until(self, predicate: Callable[[], bool], description: str) -> None:
        deadline = time.monotonic() + self.timeout_s
        while rclpy.ok() and not predicate():
            if time.monotonic() >= deadline:
                raise CalibrationError(f"timed out waiting for {description}")
            rclpy.spin_once(self, timeout_sec=0.1)

    def _joint_feedback_is_fresh(self) -> bool:
        return (
            self.last_joint_feedback > 0.0
            and time.monotonic() - self.last_joint_feedback <= 0.5
        )

    def _service_call(self, client, request, description: str):
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=self.timeout_s)
        if not future.done() or future.result() is None:
            raise CalibrationError(f"timed out calling {description}")
        return future.result()

    def _wait_for_interfaces(self) -> None:
        self._spin_until(self._joint_feedback_is_fresh, "fresh /joint_states feedback")
        self._spin_until(
            lambda: self.tcp_frame_valid is True,
            "valid /ezgripper/tcp_frame_valid guard state",
        )
        for client, description in (
            (self.controller_client, "controller manager"),
            (self.tracker_client, "AprilTag tracker health service"),
            (self.take_sample_client, "easy_handeye take-sample service"),
            (self.get_samples_client, "easy_handeye sample-list service"),
        ):
            if not client.wait_for_service(timeout_sec=self.timeout_s):
                raise CalibrationError(f"{description} is unavailable")
        if not self.move_group_client.wait_for_server(timeout_sec=self.timeout_s):
            raise CalibrationError("MoveIt /move_action is unavailable")
        if not self.execute_client.wait_for_server(timeout_sec=self.timeout_s):
            raise CalibrationError("MoveIt /execute_trajectory is unavailable")
        # Service/action discovery does not dispatch subscription callbacks.
        # Refresh joint feedback before applying the strict safety-age check.
        self._spin_until(self._joint_feedback_is_fresh, "fresh /joint_states feedback")

    def _check_preconditions(self) -> None:
        if self.tcp_frame_valid is not True:
            raise CalibrationError("EZGripper TCP frame guard is invalid")
        if not self._joint_feedback_is_fresh():
            raise CalibrationError("joint feedback is stale")
        if self.execute_enabled:
            if self.robot_program_running is None:
                self._spin_until(
                    lambda: self.robot_program_running is not None,
                    "robot-program state",
                )
            if not self.robot_program_running:
                raise CalibrationError("the UR External Control program is not running")

        response = self._service_call(
            self.controller_client,
            ListControllers.Request(),
            "controller-manager list",
        )
        states = {controller.name: controller.state for controller in response.controller}
        if states.get(self.required_controller) != "active":
            raise CalibrationError(
                f"required controller {self.required_controller!r} is not active; "
                f"reported state: {states.get(self.required_controller, 'missing')}"
            )

        health = self._service_call(
            self.tracker_client,
            Trigger.Request(),
            "AprilTag tracker health",
        )
        if not health.success:
            raise CalibrationError(f"AprilTag tracking is not ready: {health.message}")

    def _reference_pose(self) -> Pose:
        try:
            transform = self.tf_buffer.lookup_transform(
                self.base_frame,
                self.effector_frame,
                Time(),
                timeout=Duration(seconds=self.timeout_s),
            )
        except tf2_ros.TransformException as exc:
            raise CalibrationError(
                f"cannot resolve {self.base_frame} -> {self.effector_frame}: {exc}"
            ) from exc
        pose = Pose()
        pose.position.x = transform.transform.translation.x
        pose.position.y = transform.transform.translation.y
        pose.position.z = transform.transform.translation.z
        pose.orientation = transform.transform.rotation
        return pose

    def _goal_constraints(self, pose: Pose, label: str) -> Constraints:
        volume = SolidPrimitive()
        volume.type = SolidPrimitive.BOX
        diameter = self.position_tolerance_m * 2.0
        volume.dimensions = [diameter, diameter, diameter]
        region_pose = Pose()
        region_pose.position = pose.position
        region_pose.orientation.w = 1.0

        position = PositionConstraint()
        position.header.frame_id = self.base_frame
        position.link_name = self.effector_frame
        position.constraint_region.primitives = [volume]
        position.constraint_region.primitive_poses = [region_pose]
        position.weight = 1.0

        orientation = OrientationConstraint()
        orientation.header.frame_id = self.base_frame
        orientation.link_name = self.effector_frame
        orientation.orientation = pose.orientation
        orientation.absolute_x_axis_tolerance = self.orientation_tolerance_rad
        orientation.absolute_y_axis_tolerance = self.orientation_tolerance_rad
        orientation.absolute_z_axis_tolerance = self.orientation_tolerance_rad
        orientation.parameterization = OrientationConstraint.ROTATION_VECTOR
        orientation.weight = 1.0

        constraints = Constraints()
        constraints.name = label
        constraints.position_constraints = [position]
        constraints.orientation_constraints = [orientation]
        return constraints

    def _plan(self, pose: Pose, label: str):
        goal = MoveGroup.Goal()
        goal.request.group_name = self.planning_group
        goal.request.num_planning_attempts = self.planning_attempts
        goal.request.allowed_planning_time = self.planning_time_s
        goal.request.max_velocity_scaling_factor = self.velocity_scaling
        goal.request.max_acceleration_scaling_factor = self.acceleration_scaling
        goal.request.start_state.is_diff = True
        goal.request.goal_constraints = [self._goal_constraints(pose, label)]
        goal.planning_options.plan_only = True
        goal.planning_options.replan = False
        goal.planning_options.planning_scene_diff.is_diff = True

        send_future = self.move_group_client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, send_future, timeout_sec=self.timeout_s)
        if not send_future.done() or send_future.result() is None:
            raise CalibrationError(f"timed out submitting plan for {label}")
        handle = send_future.result()
        if not handle.accepted:
            raise CalibrationError(f"MoveIt rejected the planning goal for {label}")
        self.active_goal_handle = handle
        result_future = handle.get_result_async()
        rclpy.spin_until_future_complete(
            self,
            result_future,
            timeout_sec=self.planning_time_s + self.timeout_s,
        )
        self.active_goal_handle = None
        if not result_future.done() or result_future.result() is None:
            raise CalibrationError(f"planning timed out for {label}")
        result = result_future.result().result
        if result.error_code.val != MoveItErrorCodes.SUCCESS:
            raise CalibrationError(
                f"planning failed for {label}: code {result.error_code.val} "
                f"{result.error_code.message}"
            )
        if not result.planned_trajectory.joint_trajectory.points:
            raise CalibrationError(f"MoveIt returned an empty trajectory for {label}")
        return result.planned_trajectory, result.planning_time

    def _execute(self, trajectory, label: str) -> None:
        starting_positions = dict(self.joint_positions)
        goal = ExecuteTrajectory.Goal()
        goal.trajectory = trajectory
        send_future = self.execute_client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, send_future, timeout_sec=self.timeout_s)
        if not send_future.done() or send_future.result() is None:
            raise CalibrationError(f"timed out submitting trajectory for {label}")
        handle = send_future.result()
        if not handle.accepted:
            raise CalibrationError(f"MoveIt rejected trajectory execution for {label}")
        self.active_goal_handle = handle
        result_future = handle.get_result_async()
        duration = _duration_seconds(
            trajectory.joint_trajectory.points[-1].time_from_start
        )
        rclpy.spin_until_future_complete(
            self,
            result_future,
            timeout_sec=duration + self.timeout_s,
        )
        self.active_goal_handle = None
        if not result_future.done() or result_future.result() is None:
            handle.cancel_goal_async()
            raise CalibrationError(
                f"execution timed out for {label}; cancellation was requested"
            )
        result = result_future.result().result
        if result.error_code.val != MoveItErrorCodes.SUCCESS:
            raise CalibrationError(
                f"execution failed for {label}: code {result.error_code.val} "
                f"{result.error_code.message}"
            )
        self._verify_trajectory_target(trajectory, starting_positions, label)

    @staticmethod
    def _angular_distance(left: float, right: float) -> float:
        return abs(math.atan2(math.sin(left - right), math.cos(left - right)))

    def _verify_trajectory_target(
        self,
        trajectory,
        starting_positions: dict[str, float],
        label: str,
    ) -> None:
        names = list(trajectory.joint_trajectory.joint_names)
        final_positions = list(trajectory.joint_trajectory.points[-1].positions)
        if len(names) != len(final_positions):
            raise CalibrationError(f"trajectory target for {label} is malformed")
        target = dict(zip(names, final_positions, strict=True))
        deadline = time.monotonic() + self.timeout_s
        max_error = math.inf
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
            has_all_joints = target.keys() <= self.joint_positions.keys()
            if not self._joint_feedback_is_fresh() or not has_all_joints:
                continue
            max_error = max(
                self._angular_distance(self.joint_positions[name], value)
                for name, value in target.items()
            )
            if max_error <= self.joint_goal_tolerance:
                common_start_names = target.keys() & starting_positions.keys()
                if not common_start_names:
                    raise CalibrationError(
                        f"cannot verify physical displacement for {label}"
                    )
                displacement = max(
                    self._angular_distance(
                        self.joint_positions[name], starting_positions[name]
                    )
                    for name in common_start_names
                )
                print(
                    f"Verified {label}: maximum joint displacement "
                    f"{math.degrees(displacement):.2f} deg; final error "
                    f"{math.degrees(max_error):.3f} deg."
                )
                return
        raise CalibrationError(
            f"controller reported success for {label}, but joint feedback did not "
            f"reach the target (maximum error {math.degrees(max_error):.3f} deg)"
        )

    def _wait_until_stationary(self) -> None:
        stable_since: float | None = None
        deadline = time.monotonic() + self.timeout_s + self.settle_time_s
        while rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.05)
            now = time.monotonic()
            fresh = now - self.last_joint_feedback <= 0.5
            slow = self.observed_joint_velocity <= self.max_joint_velocity
            if fresh and slow:
                if stable_since is None:
                    stable_since = now
                if now - stable_since >= self.settle_time_s:
                    return
            else:
                stable_since = None
            if now >= deadline:
                raise CalibrationError("robot did not become stationary before timeout")

    def _sample_count(self) -> int:
        response = self._service_call(
            self.get_samples_client,
            TakeSample.Request(),
            "easy_handeye sample list",
        )
        return len(response.samples.samples)

    def _wait_for_tracker_stable(self) -> None:
        consecutive_ready = 0
        required_ready = 5
        last_message = "no tracker response"
        deadline = time.monotonic() + self.timeout_s
        while rclpy.ok() and time.monotonic() < deadline:
            health = self._service_call(
                self.tracker_client,
                Trigger.Request(),
                "AprilTag tracker health",
            )
            last_message = health.message
            if health.success:
                consecutive_ready += 1
                if consecutive_ready >= required_ready:
                    return
            else:
                consecutive_ready = 0
            rclpy.spin_once(self, timeout_sec=0.1)
        raise CalibrationError(
            "AprilTag tracking did not become stable before timeout: "
            f"{last_message}"
        )

    def _take_sample(self, index: int, label: str) -> None:
        self._check_preconditions()
        self._wait_until_stationary()
        self._wait_for_tracker_stable()
        confirmation = input(
            f"Type SAMPLE {index} to capture easy_handeye pose {index} "
            f"({label}): "
        ).strip()
        if confirmation != f"SAMPLE {index}":
            raise CalibrationError("sample confirmation was not accepted")
        # Recheck after operator input in case either the robot or tag moved.
        self._check_preconditions()
        self._wait_until_stationary()
        self._wait_for_tracker_stable()
        before = self._sample_count()
        response = self._service_call(
            self.take_sample_client,
            TakeSample.Request(),
            "easy_handeye take sample",
        )
        after = len(response.samples.samples)
        if after != before + 1:
            raise CalibrationError(
                f"easy_handeye did not append exactly one sample ({before} -> {after})"
            )
        print(f"Accepted sample {index}; easy_handeye now has {after} samples.")

    @staticmethod
    def _pose_for_target(reference: Pose, target: OrientationTarget) -> Pose:
        pose = Pose()
        pose.position = reference.position
        pose.orientation.x = target.quaternion_xyzw[0]
        pose.orientation.y = target.quaternion_xyzw[1]
        pose.orientation.z = target.quaternion_xyzw[2]
        pose.orientation.w = target.quaternion_xyzw[3]
        return pose

    def run(self) -> int:
        print("Waiting for ROS, MoveIt, controller, easy_handeye, and tracker...")
        self._wait_for_interfaces()
        self._check_preconditions()
        reference = self._reference_pose()
        targets = calibration_orientation_targets(
            (
                reference.orientation.x,
                reference.orientation.y,
                reference.orientation.z,
                reference.orientation.w,
            ),
            self.angular_offsets_deg,
        )
        print(
            f"Reference position in {self.base_frame}: "
            f"({reference.position.x:+.4f}, {reference.position.y:+.4f}, "
            f"{reference.position.z:+.4f}) m"
        )
        print(f"Prepared {len(targets)} orientation-only calibration poses.")

        if self.execute_enabled:
            existing_samples = self._sample_count()
            if existing_samples:
                raise CalibrationError(
                    "easy_handeye already contains "
                    f"{existing_samples} sample(s); restart the calibration launch "
                    "or remove all samples before starting a new motion sequence"
                )
            print(
                "PHYSICAL EXECUTION ENABLED. Clear the workcell, use a 5-10% "
                "pendant speed slider, hold the enabling device, and keep the "
                "emergency stop reachable."
            )
            self._take_sample(1, targets[0].label)

        for index, target in enumerate(targets[1:], start=2):
            self._check_preconditions()
            pose = self._pose_for_target(reference, target)
            trajectory, planning_time = self._plan(pose, target.label)
            trajectory_duration = _duration_seconds(
                trajectory.joint_trajectory.points[-1].time_from_start
            )
            print(
                f"Pose {index}/{len(targets)}: {target.label}; planned in "
                f"{planning_time:.3f} s, trajectory duration "
                f"{trajectory_duration:.3f} s, "
                f"{len(trajectory.joint_trajectory.points)} points"
            )
            if not self.execute_enabled:
                continue
            confirmation = input(
                f"Type MOVE {index} to execute this exact collision-checked plan: "
            ).strip()
            if confirmation != f"MOVE {index}":
                raise CalibrationError("motion confirmation was not accepted")
            self._execute(trajectory, target.label)
            self._take_sample(index, target.label)

        if not self.execute_enabled:
            print("DRY RUN complete; no trajectories or samples were executed.")
            return 0

        if self.return_to_start:
            self._check_preconditions()
            trajectory, planning_time = self._plan(reference, "return to reference")
            print(f"Return-to-reference plan completed in {planning_time:.3f} s.")
            confirmation = input(
                "Type RETURN to execute the separately planned return trajectory: "
            ).strip()
            if confirmation == "RETURN":
                self._execute(trajectory, "return to reference")
            else:
                print("Return canceled; the robot remains at its last sample pose.")

        print(
            "Collection complete. Review the 13 samples in the easy_handeye GUI, "
            "then compute and save the calibration."
        )
        return 0

    def request_cancel(self) -> None:
        if self.active_goal_handle is not None:
            self.active_goal_handle.cancel_goal_async()


def main(args=None) -> None:
    parser = build_parser()
    parsed, ros_args = parser.parse_known_args(args=args)
    rclpy.init(args=ros_args)
    node = ConfirmedMoveItSampler(
        execute=parsed.execute,
        return_to_start=parsed.return_to_start,
    )
    exit_code = 0
    try:
        exit_code = node.run()
    except KeyboardInterrupt:
        node.request_cancel()
        print("\nInterrupted; active motion cancellation was requested.", file=sys.stderr)
        exit_code = 130
    except CalibrationError as exc:
        node.request_cancel()
        print(f"Calibration stopped safely: {exc}", file=sys.stderr)
        exit_code = 2
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    raise SystemExit(exit_code)


if __name__ == "__main__":
    main()
