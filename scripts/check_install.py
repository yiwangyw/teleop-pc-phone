"""Smoke-test the installed packages and profiles without creating ROS nodes."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from android_moba_teleop.app import _default_config_path as phone_config
from android_moba_teleop.settings import load_settings
from easy_handeye2.handeye_sampler import HandeyeSampler
from ezgripper_description.paths import project_root
from ezgripper_description.tcp_frame_guard import _calibration_is_authoritative
from multiview_teleop.app import _default_config_path as pc_config
from multiview_teleop.bootstrap.config_loader import load_configuration
from teleop_fps_interfaces.msg import CartesianTarget


def main():
    root = Path(__file__).resolve().parents[1]
    assert project_root() == root, "Check TELEOP_ROOT and sourced workspaces"
    for package in (
        "android_moba_teleop", "ezgripper_description", "ezgripper_ros2",
        "multiview_teleop", "teleop_fps_interfaces", "teleop_recording",
        "teleop_fps_external_calibration", "easy_handeye2", "easy_handeye2_msgs",
    ):
        share = Path(get_package_share_directory(package))
        assert share.is_relative_to(root / "ros2_ws/install"), f"Wrong overlay for {package}"
    assert hasattr(HandeyeSampler, "_get_latest_common_transforms")
    assert CartesianTarget().input_sequence_id == 0
    pc = load_configuration(pc_config())
    phone = load_settings(phone_config())
    shared = load_configuration(phone.multiview_application_file)
    assert pc.robot == shared.robot and pc.cartesian == shared.cartesian
    assert pc.robot.tool_frame == "ezgripper_tcp"
    assert phone.server.auth_token_file.parent == root / ".secrets/android_moba_teleop"
    tcp = Path(get_package_share_directory("ezgripper_description")) / "config/ezgripper_tcp_v1.yaml"
    local = root / "ros2_ws/src/ezgripper_description/config/ezgripper_tcp_v1.yaml"
    expected = local if local.exists() else local.parent / "template" / local.name
    assert tcp.read_bytes() == expected.read_bytes(), "Rebuild to install the current TCP file"
    if not local.exists():
        assert not _calibration_is_authoritative(tcp)
    print("Installed PC, phone, interfaces and calibration packages loaded. No hardware accessed.")


if __name__ == "__main__":
    main()
