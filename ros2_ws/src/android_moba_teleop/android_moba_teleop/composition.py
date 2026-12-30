from __future__ import annotations

import threading
from dataclasses import dataclass, field, replace

from multiview_teleop.adapters.mappings import ExistingMappingAdapter
from multiview_teleop.adapters.robots.ur_ros2 import UrRos2Backend
from multiview_teleop.adapters.trajectories import ExistingTrajectoryAdapter
from multiview_teleop.application import (
    InputController,
    SystemStateStore,
    TargetPoseStore,
    TeleopSession,
)
from multiview_teleop.bootstrap.config_loader import LoadedConfiguration, load_configuration
from multiview_teleop.domain.command import CommandResult

from .settings import AndroidTeleopSettings
from .orientation import fixed_view_quaternion


@dataclass(slots=True)
class AndroidRuntimeComposition:
    config: LoadedConfiguration
    backend: UrRos2Backend
    mapping: ExistingMappingAdapter
    trajectory: ExistingTrajectoryAdapter
    session: TeleopSession
    input_controller: InputController
    system_store: SystemStateStore
    stop_event: threading.Event
    view_quaternion: tuple[float, float, float, float]
    motion_fault: threading.Event = field(default_factory=threading.Event)
    ros_thread: threading.Thread | None = None

    def start(self) -> None:
        self.backend.state_port.start()
        self.ros_thread = threading.Thread(
            target=self.backend.spin,
            args=(self.stop_event,),
            name="android-moba-ros-executor",
            daemon=False,
        )
        self.ros_thread.start()

    def shutdown(self) -> None:
        self.input_controller.stop()
        self.session.stop_accepting_input()
        self.stop_event.set()
        self.trajectory.shutdown()
        self.backend.state_port.shutdown()
        if self.ros_thread is not None:
            self.ros_thread.join(timeout=3.0)


def compose_android_teleop(settings: AndroidTeleopSettings) -> AndroidRuntimeComposition:
    """Compose the phone presentation around the repository's real UR backend."""

    config = load_configuration(settings.multiview_application_file)
    # Phone control has no fixed base-frame XYZ box. Share this descriptor with
    # both input mapping and the backend, including its interpolated references.
    config = replace(config, robot=replace(config.robot, workspace=None))
    if config.robot.base_frame != "base" or config.robot.tool_frame != "ezgripper_tcp":
        raise ValueError(
            "Android teleop requires the repository's canonical base -> ezgripper_tcp frames"
        )
    backend = UrRos2Backend(config.robot, config.robot_settings)
    camera = settings.camera
    mapping = ExistingMappingAdapter.from_files(
        {
            "front": (
                camera.width,
                camera.height,
                camera.intrinsics_file,
                camera.handeye_calibration_file,
                camera.optical_frame,
            )
        },
        expected_base_frame=config.robot.base_frame,
        expected_tool_frame=config.robot.tool_frame,
    )
    trajectory = ExistingTrajectoryAdapter(backend.command_port)
    system_store = SystemStateStore()
    session = TeleopSession(
        backend.state_port,
        backend.command_port,
        trajectory,
        mapping,
        TargetPoseStore(config.robot.base_frame),
        system_store,
        config.robot,
    )
    input_controller = InputController(
        session,
        system_store,
        config.keys,
        z_step_m=config.control.z_step_m,
        mouse_xy_deadband_px=config.control.mouse_xy_deadband_px,
        mouse_xy_filter_alpha=config.control.mouse_xy_filter_alpha,
        rotation_step_deg=config.control.rotation_step_deg,
        rotation_speed_scale=config.control.rotation_speed_scale,
        preserve_drag_target_orientation=True,
    )
    input_controller.set_front_focus(True)
    composition = AndroidRuntimeComposition(
        config=config,
        backend=backend,
        mapping=mapping,
        trajectory=trajectory,
        session=session,
        input_controller=input_controller,
        system_store=system_store,
        stop_event=threading.Event(),
        view_quaternion=fixed_view_quaternion(
            mapping.camera_orientation_in_base("front"), camera.display_rotation_degrees_cw
        ),
    )
    # Latch asynchronous motion failures before subsequent target updates can
    # overwrite the general-purpose command status. Gripper/speed are independent.
    def latch_motion_failure(result: CommandResult) -> None:
        if not result.accepted and not result.status.startswith(
            ("gripper_", "speed_", "invalid_speed_")
        ):
            composition.motion_fault.set()

    backend.command_port.register_result_callback(latch_motion_failure)
    return composition
