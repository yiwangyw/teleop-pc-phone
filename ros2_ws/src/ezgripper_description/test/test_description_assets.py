from pathlib import Path
import xml.etree.ElementTree as ET

import yaml

from ezgripper_description.tcp_frame_guard import _calibration_is_authoritative


PACKAGE_ROOT = Path(__file__).resolve().parents[1]


def test_description_has_canonical_links_and_primitive_collision_model() -> None:
    text = (PACKAGE_ROOT / "urdf" / "ur3e_ezgripper.urdf.xacro").read_text()
    for link in ("ezgripper_mount", "ezgripper_body", "ezgripper_tcp"):
        assert f'<link name="{link}"' in text
    assert "<cylinder" in text
    assert "<box" in text
    assert "<mesh" not in text
    assert "xacro.load_yaml('$(arg tcp_params_file)')" in text


def test_srdf_chain_ends_at_ezgripper_tcp_and_includes_mount_exclusions() -> None:
    root = ET.parse(PACKAGE_ROOT / "srdf" / "ur3e_ezgripper.srdf.xacro").getroot()
    chain = root.find("./group[@name='ur_manipulator']/chain")
    assert chain is not None
    assert chain.attrib == {"base_link": "base_link", "tip_link": "ezgripper_tcp"}
    gripper_pairs = {
        (entry.attrib["link1"], entry.attrib["link2"])
        for entry in root.findall("disable_collisions")
        if "ezgripper" in entry.attrib["link1"] or "ezgripper" in entry.attrib["link2"]
    }
    assert gripper_pairs == {
        ("wrist_2_link", "ezgripper_mount"),
        ("wrist_3_link", "ezgripper_mount"),
        ("wrist_3_link", "ezgripper_body"),
        ("tool0", "ezgripper_mount"),
        ("ezgripper_mount", "ezgripper_body"),
        ("ezgripper_body", "ezgripper_tcp"),
    }
    disabled_pairs = {
        (entry.attrib["link1"], entry.attrib["link2"])
        for entry in root.findall("disable_collisions")
    }
    assert {
        ("tool0", "wrist_1_link"),
        ("tool0", "wrist_2_link"),
        ("wrist_1_link", "wrist_3_link"),
    } <= disabled_pairs


def test_distributed_template_cannot_enable_motion() -> None:
    path = PACKAGE_ROOT / "config/template/ezgripper_tcp_v1.yaml"
    assert yaml.safe_load(path.read_text())["calibration"]["state"] == "uncalibrated"
    assert not _calibration_is_authoritative(path)


def test_authoritative_file_requires_versioned_fifty_sample_capture(tmp_path: Path) -> None:
    path = tmp_path / "captured.yaml"
    path.write_text(
        yaml.safe_dump(
            {
                "schema_version": 1,
                "calibration": {"state": "captured", "sample_count": 50},
            }
        )
    )
    assert _calibration_is_authoritative(path)


def test_failed_tcp_wait_never_launches_control_nodes():
    from types import SimpleNamespace
    from launch.actions import Shutdown
    from ezgripper_description.launch_guard import after_valid_tcp

    servo, interface = object(), object()
    callback = after_valid_tcp(servo, interface)
    assert callback(SimpleNamespace(returncode=0), None) == [servo, interface]
    for code in (1, 2, -15):
        action, = callback(SimpleNamespace(returncode=code), None)
        assert isinstance(action, Shutdown)
