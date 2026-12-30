from __future__ import annotations

from collections.abc import Callable

from ....domain.joint import JointSample
from ....domain.robot import RobotDescriptor, RobotState


class UrRobotStateAdapter:
    def __init__(self, runtime: object) -> None:
        self._runtime = runtime

    def start(self) -> None:
        self._runtime.start()

    def shutdown(self) -> None:
        self._runtime.shutdown()

    def get_descriptor(self) -> RobotDescriptor:
        return self._runtime.descriptor

    def get_latest_robot_state(self) -> RobotState | None:
        return self._runtime.get_latest_robot_state()

    def get_latest_joint_sample(self) -> JointSample | None:
        return self._runtime.get_latest_joint_sample()

    def register_robot_state_callback(self, callback: Callable[[RobotState], None]) -> None:
        self._runtime.register_robot_state_callback(callback)

    def register_joint_state_callback(self, callback: Callable[[JointSample], None]) -> None:
        self._runtime.register_joint_state_callback(callback)

    def register_connection_callback(self, callback: Callable[[bool], None]) -> None:
        self._runtime.register_connection_callback(callback)
