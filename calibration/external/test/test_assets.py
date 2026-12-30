from pathlib import Path


PACKAGE_ROOT = Path(__file__).resolve().parents[1]


def test_runtime_config_locks_requested_frames_and_tag_size():
    config_text = (PACKAGE_ROOT / "config" / "external_camera.yaml").read_text()

    assert "camera_device: /dev/v4l/by-id/REPLACE_TOP" in config_text
    assert "tag_family: tag36h11" in config_text
    assert "tag_id: 0" in config_text
    assert "tag_size_m: 0.080" in config_text
    assert "camera_frame: camera_video2_optical_frame" in config_text
    assert "tag_frame: tag_0" in config_text
    assert "effector_frame: ezgripper_tcp" in config_text
    assert "tcp_frame_valid_topic: /ezgripper/tcp_frame_valid" in config_text
    assert "effector_frame: tool0" not in config_text


def test_launch_uses_eye_on_base_frame_contract():
    launch_text = (PACKAGE_ROOT / "launch" / "calibrate.launch.py").read_text()

    assert (
        'DeclareLaunchArgument("camera_device", default_value="/dev/v4l/by-id/REPLACE_TOP")'
        in launch_text
    )
    assert 'package="easy_handeye2"' in launch_text
    assert 'executable="handeye_server"' in launch_text
    assert 'executable="rqt_calibrator.py"' in launch_text
    assert '"calibration_type": "eye_on_base"' in launch_text
    assert '"robot_base_frame": "base"' in launch_text
    assert '"robot_effector_frame": "ezgripper_tcp"' in launch_text
    assert "ezgripper_moveit.launch.py" in launch_text
    assert 'camera_frame = LaunchConfiguration("camera_frame")' in launch_text
    assert 'intrinsics_file = LaunchConfiguration("intrinsics_file")' in launch_text
    assert '"camera_frame": camera_frame' in launch_text
    assert '"intrinsics_file": intrinsics_file' in launch_text
    assert '"tracking_base_frame": camera_frame' in launch_text
    assert '"tracking_marker_frame": "tag_0"' in launch_text


def test_calibration_launch_does_not_publish_upstream_dummy_transform():
    launch_text = (PACKAGE_ROOT / "launch" / "calibrate.launch.py").read_text()

    assert "static_transform_publisher" not in launch_text


def test_runner_uses_verified_real_ur3e_connection():
    runner_text = (PACKAGE_ROOT / "run_external_calibration.sh").read_text()

    assert "TELEOP_UR_ROBOT_IP:-}" in runner_text
    assert "ezgripper_ros2 ur3e_ezgripper.launch.py" in runner_text
    assert "start_gripper:=false" in runner_text
    assert 'kinematics_params_file:="${robot_calibration_file}"' in runner_text
    assert 'dds_transport="${FASTDDS_BUILTIN_TRANSPORTS:-UDPv4}"' in runner_text
    assert 'export FASTDDS_BUILTIN_TRANSPORTS="${dds_transport}"' in runner_text


def test_runner_resolves_camera_specific_names_frames_and_intrinsics():
    runner_text = (PACKAGE_ROOT / "run_external_calibration.sh").read_text()

    assert "TELEOP_HANDEYE_CAMERA_PROFILE" in runner_text
    assert "TELEOP_HANDEYE_INTRINSICS_FILE" in runner_text
    assert "ur3e_external_${camera_profile}" in runner_text
    assert "camera_${camera_profile}_optical_frame" in runner_text
    assert 'camera_"${camera_profile}"_intrinsics.yaml' in runner_text
    assert 'intrinsics_file:="${intrinsics_file}"' in runner_text
    assert 'camera_frame:="${camera_frame}"' in runner_text
    assert 'calibration_name:="${calibration_name}"' in runner_text
    for profile, role in (("video2", "TOP"), ("video4", "SIDE"), ("video6", "FRONT")):
        assert f"{profile}) camera_profile={profile}; camera_device=" in runner_text
        assert f"TELEOP_CAMERA_{role}" in runner_text


def test_native_installer_applies_easy_handeye_gui_patch():
    repository_root = PACKAGE_ROOT.parents[1]
    installer_text = (repository_root / "scripts" / "prepare_handeye.sh").read_text()
    patch_path = (
        repository_root
        / "ros2_ws"
        / "patches"
        / "easy_handeye2.patch"
    )

    assert patch_path.is_file()
    assert "apply --unidiff-zero" in installer_text
    assert "easy_handeye2.patch" in installer_text
    patch_text = patch_path.read_text()
    assert "save_samples_client" in patch_text
    assert "self.client.save_samples()" in patch_text
    assert "Save Calibration + Samples" in patch_text


def test_sampler_matches_retained_ur_program_state_qos():
    sampler_text = (
        PACKAGE_ROOT
        / "teleop_fps_external_calibration"
        / "confirmed_moveit_sampler.py"
    ).read_text()

    assert "DurabilityPolicy.TRANSIENT_LOCAL" in sampler_text
    assert "ReliabilityPolicy.RELIABLE" in sampler_text
    assert 'CalibrationError("robot-program state is stale")' not in sampler_text
