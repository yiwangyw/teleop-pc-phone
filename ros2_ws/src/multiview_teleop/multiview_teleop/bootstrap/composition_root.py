from __future__ import annotations

from dataclasses import dataclass, replace
from pathlib import Path
from typing import Any

from ..adapters.cameras import OpenCVCameraSource
from ..adapters.mappings import ExistingMappingAdapter
from ..adapters.robots import register_robot_adapters
from ..adapters.trajectories import ExistingTrajectoryAdapter
from ..application import InputController, SystemStateStore, TargetPoseStore, TeleopSession
from ..domain.pose import multiply_quaternions
from ..ports.camera_source_port import CameraSourcePort
from .adapter_registry import AdapterRegistry
from .config_loader import LoadedConfiguration, load_configuration


@dataclass(slots=True)
class RuntimeComposition:
    config: LoadedConfiguration
    backend: Any
    trajectory: ExistingTrajectoryAdapter
    session: TeleopSession
    input_controller: InputController
    system_store: SystemStateStore
    camera_sources: dict[str, CameraSourcePort]

    def shutdown_adapters(self) -> None:
        self.trajectory.shutdown()
        self.backend.state_port.shutdown()


def compose_application(
    application_file: str | Path,
    cartesian_teleop_file: str | Path | None = None,
) -> RuntimeComposition:
    config = load_configuration(application_file, cartesian_teleop_file)
    # Desktop control, like phone control, omits the fixed base-frame XYZ box.
    # Input handling and the backend must use the same unbounded descriptor.
    config = replace(config, robot=replace(config.robot, workspace=None))
    calibration_by_id = {
        value.camera_id: value for value in config.camera_calibrations
    }
    mapping = ExistingMappingAdapter.from_files(
        {
            camera.camera_id: (
                camera.width,
                camera.height,
                calibration_by_id[camera.camera_id].intrinsics_file,
                calibration_by_id[camera.camera_id].handeye_calibration_file,
                calibration_by_id[camera.camera_id].optical_frame,
            )
            for camera in config.cameras
            # Both selectable main views require validated pose mappings.
            # The top overview still needs no hand-eye calibration.
            if camera.role in {"front", "side"}
        },
        expected_base_frame=config.robot.base_frame,
        expected_tool_frame=config.robot.tool_frame,
    )
    registry = AdapterRegistry()
    register_robot_adapters(registry)
    backend = registry.create(
        config.robot.backend_name, config.robot, config.robot_settings
    )
    trajectory = ExistingTrajectoryAdapter(
        backend.command_port,
    )
    system_store = SystemStateStore()
    target_store = TargetPoseStore(config.robot.base_frame)
    session = TeleopSession(
        backend.state_port,
        backend.command_port,
        trajectory,
        mapping,
        target_store,
        system_store,
        config.robot,
    )
    front_camera = next(camera for camera in config.cameras if camera.role == "front")
    # The desktop displays unrotated, unmirrored optical images. Rotate optical
    # axes by pi about X: view X right, Y up, Z to observer.
    control_camera_views = {
        camera.camera_id: multiply_quaternions(
            mapping.camera_orientation_in_base(camera.camera_id),
            (1.0, 0.0, 0.0, 0.0),
        )
        if config.control.rotation_frame == "view" else None
        for camera in config.cameras if camera.role in {"front", "side"}
    }
    input_controller = InputController(
        session,
        system_store,
        config.keys,
        z_step_m=config.control.z_step_m,
        mouse_xy_deadband_px=config.control.mouse_xy_deadband_px,
        mouse_xy_filter_alpha=config.control.mouse_xy_filter_alpha,
        rotation_step_deg=config.control.rotation_step_deg,
        rotation_speed_scale=config.control.rotation_speed_scale,
        active_camera_id=front_camera.camera_id,
        control_camera_views=control_camera_views,
    )
    camera_sources: dict[str, CameraSourcePort] = {
        camera.camera_id: OpenCVCameraSource(camera) for camera in config.cameras
    }
    return RuntimeComposition(
        config=config,
        backend=backend,
        trajectory=trajectory,
        session=session,
        input_controller=input_controller,
        system_store=system_store,
        camera_sources=camera_sources,
    )
