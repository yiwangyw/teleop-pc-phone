"""Build one EZGripper-aware MoveIt model for every real UR3e runtime."""

from __future__ import annotations

from pathlib import Path
from typing import Any

from ament_index_python.packages import get_package_share_directory
from moveit_configs_utils import MoveItConfigsBuilder


def build_moveit_config(
    *,
    ur_type: Any,
    kinematics_params: Any,
    tcp_params_file: Any,
    use_mock_hardware: Any = "false",
):
    description_share = Path(get_package_share_directory("ezgripper_description"))
    return (
        MoveItConfigsBuilder(robot_name="ur", package_name="ur_moveit_config")
        .robot_description(
            file_path=str(description_share / "urdf" / "ur3e_ezgripper.urdf.xacro"),
            mappings={
                "name": ur_type,
                "ur_type": ur_type,
                "kinematics_params": kinematics_params,
                "tcp_params_file": tcp_params_file,
                "use_mock_hardware": use_mock_hardware,
            },
        )
        .robot_description_semantic(
            file_path=str(description_share / "srdf" / "ur3e_ezgripper.srdf.xacro"),
            mappings={"name": ur_type},
        )
        .to_moveit_configs()
    )
