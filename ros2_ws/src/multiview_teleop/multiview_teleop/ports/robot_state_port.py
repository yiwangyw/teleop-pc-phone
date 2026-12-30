from __future__ import annotations

from collections.abc import Callable
from typing import Protocol

from ..domain.joint import JointSample
from ..domain.robot import RobotDescriptor, RobotState

RobotStateCallback = Callable[[RobotState], None]
JointStateCallback = Callable[[JointSample], None]
ConnectionCallback = Callable[[bool], None]


class RobotStatePort(Protocol):
    def start(self) -> None: ...

    def shutdown(self) -> None: ...

    def get_descriptor(self) -> RobotDescriptor: ...

    def get_latest_robot_state(self) -> RobotState | None: ...

    def get_latest_joint_sample(self) -> JointSample | None: ...

    def register_robot_state_callback(self, callback: RobotStateCallback) -> None: ...

    def register_joint_state_callback(self, callback: JointStateCallback) -> None: ...

    def register_connection_callback(self, callback: ConnectionCallback) -> None: ...
