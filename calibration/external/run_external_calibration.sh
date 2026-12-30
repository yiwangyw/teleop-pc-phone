#!/usr/bin/env bash
set -euo pipefail

script_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
repository_root="$(cd "${script_dir}/../.." && pwd)"
case "${TELEOP_HANDEYE_CAMERA_PROFILE:-}" in
    video6) camera_profile=video6; camera_device="${TELEOP_CAMERA_FRONT:-}" ;;
    video4) camera_profile=video4; camera_device="${TELEOP_CAMERA_SIDE:-}" ;;
    video2) camera_profile=video2; camera_device="${TELEOP_CAMERA_TOP:-}" ;;
    *) camera_profile=""; camera_device="" ;;
esac
camera_frame="${TELEOP_HANDEYE_CAMERA_FRAME:-camera_${camera_profile}_optical_frame}"
calibration_name="${TELEOP_HANDEYE_CALIBRATION_NAME:-ur3e_external_${camera_profile}}"
intrinsics_file="${TELEOP_HANDEYE_INTRINSICS_FILE:-}"
output_dir="${TELEOP_HANDEYE_OUTPUT:-${script_dir}/output}"
runtime_home="${TELEOP_HANDEYE_RUNTIME_HOME:-${output_dir}/runtime_home}"
robot_ip="${TELEOP_UR_ROBOT_IP:-}"
robot_calibration_file="${TELEOP_UR_CALIBRATION_FILE:-${repository_root}/.ur_calibration/ur3e.yaml}"
dds_transport="${FASTDDS_BUILTIN_TRANSPORTS:-UDPv4}"
ros_setup="/opt/ros/jazzy/setup.bash"
workspace_setup="${repository_root}/ros2_ws/install/setup.bash"
sampler_config="${repository_root}/ros2_ws/install/teleop_fps_external_calibration/share/teleop_fps_external_calibration/config/external_camera.yaml"

validate_camera_profile() {
    if [[ ! "${camera_profile}" =~ ^[a-zA-Z][a-zA-Z0-9_]*$ ]]; then
        echo "Invalid camera profile: ${camera_profile}" >&2
        echo "Set TELEOP_HANDEYE_CAMERA_PROFILE to a name such as video2." >&2
        exit 2
    fi
}

resolve_intrinsics_file() {
    validate_camera_profile
    if [[ -z "${camera_device}" ]]; then
        echo "Set the matching TELEOP_CAMERA_FRONT, SIDE or TOP device." >&2
        exit 2
    fi
    if [[ -n "${intrinsics_file}" ]]; then
        if [[ ! -r "${intrinsics_file}" ]]; then
            echo "Camera intrinsics are not readable: ${intrinsics_file}" >&2
            exit 2
        fi
        intrinsics_file="$(realpath "${intrinsics_file}")"
        return
    fi

    local matches=()
    shopt -s nullglob
    matches=(
        "${repository_root}"/calibration/intrinsic/*/camera_"${camera_profile}"_intrinsics.yaml
    )
    shopt -u nullglob
    if [[ "${#matches[@]}" -eq 0 ]]; then
        echo "No intrinsics found for camera profile ${camera_profile}." >&2
        echo "Expected calibration/intrinsic/*/camera_${camera_profile}_intrinsics.yaml" >&2
        echo "Or set TELEOP_HANDEYE_INTRINSICS_FILE explicitly." >&2
        exit 2
    fi
    if [[ "${#matches[@]}" -ne 1 ]]; then
        echo "Multiple intrinsics files found for camera profile ${camera_profile}:" >&2
        printf '  %s\n' "${matches[@]}" >&2
        echo "Set TELEOP_HANDEYE_INTRINSICS_FILE to the intended file." >&2
        exit 2
    fi
    intrinsics_file="$(realpath "${matches[0]}")"
}

print_camera_profile() {
    echo "Camera profile:    ${camera_profile}"
    echo "Camera device:     ${camera_device}"
    echo "Camera intrinsics: ${intrinsics_file}"
    echo "Camera TF frame:   ${camera_frame}"
    echo "Calibration name:  ${calibration_name}"
}

usage() {
    cat <<'EOF'
Usage: run_external_calibration.sh COMMAND [ARGS]

Commands:
  setup       Build the workspace.
  profile     Resolve and print the selected camera configuration; do not open it.
  driver      Start the real UR3e driver in this terminal.
  launch      Start the camera, easy_handeye2, and MoveIt in this terminal.
  track       Start only the camera/AprilTag tracker for evaluation.
  plan        Validate the 13-sample sequence; never move or sample.
  sample      Run the confirmation-gated physical motion/sample sequence.
  publish     Publish the saved base -> camera calibration.
  evaluate    Open easy_handeye2's evaluator.
  status      Show visible ROS nodes and controller status without changing them.
  shell       Open a shell with native Jazzy and the workspace sourced.

Environment overrides:
  TELEOP_HANDEYE_CAMERA_PROFILE is required for camera operations.
    video2 (top)   -> TELEOP_CAMERA_TOP
    video4 (side)  -> TELEOP_CAMERA_SIDE
    video6 (front) -> TELEOP_CAMERA_FRONT
  TELEOP_HANDEYE_INTRINSICS_FILE (default: auto-detect by profile)
  TELEOP_HANDEYE_CALIBRATION_NAME (default: ur3e_external_PROFILE)
  TELEOP_HANDEYE_CAMERA_FRAME (default: camera_PROFILE_optical_frame)
  TELEOP_HANDEYE_OUTPUT,
  TELEOP_HANDEYE_RUNTIME_HOME, TELEOP_UR_ROBOT_IP,
  TELEOP_UR_CALIBRATION_FILE, FASTDDS_BUILTIN_TRANSPORTS (default: UDPv4)
EOF
}

if [[ "${CONDA_DEFAULT_ENV:-}" != "teleop_fps_py312" ]]; then
    if ! command -v conda >/dev/null 2>&1; then
        echo "Conda is required to enter the teleop_fps_py312 environment." >&2
        exit 2
    fi
    exec conda run --no-capture-output -n teleop_fps_py312 "$0" "$@"
fi

command="${1:-}"
if [[ -z "${command}" ]]; then
    usage
    exit 2
fi
shift

if [[ "${command}" == "setup" ]]; then
    exec "${repository_root}/scripts/build_ros2_conda.sh" "$@"
fi

if [[ ! -r "${ros_setup}" || ! -r "${workspace_setup}" ]]; then
    echo "Native ROS 2 or the local workspace is missing." >&2
    echo "Run '$0 setup' first." >&2
    exit 2
fi

set +u
# shellcheck disable=SC1090
source "${ros_setup}"
# shellcheck disable=SC1090
source "${workspace_setup}"
set -u
export FASTDDS_BUILTIN_TRANSPORTS="${dds_transport}"
export PYTHONPATH="${CONDA_PREFIX}/lib/python3.12/site-packages:/usr/lib/python3/dist-packages:${PYTHONPATH:-}"
export HOME="${runtime_home}"
export ROS_HOME="${runtime_home}/.ros"
export XDG_CONFIG_HOME="${runtime_home}/.config"
mkdir -p \
    "${output_dir}" \
    "${runtime_home}/.config" \
    "${runtime_home}/.ros" \
    "${runtime_home}/.ros2/easy_handeye2"

case "${command}" in
    profile)
        resolve_intrinsics_file
        print_camera_profile
        ;;
    driver)
        if [[ ! -r "${robot_calibration_file}" ]]; then
            echo "UR3e factory calibration is not readable: ${robot_calibration_file}" >&2
            echo "Extract it first by following README.md." >&2
            exit 2
        fi
        if [[ -z "${robot_ip}" ]]; then
            echo "TELEOP_UR_ROBOT_IP must not be empty." >&2
            exit 2
        fi
        exec ros2 launch ezgripper_ros2 ur3e_ezgripper.launch.py \
            robot_ip:="${robot_ip}" \
            kinematics_params_file:="${robot_calibration_file}" \
            start_gripper:=false \
            launch_rviz:=true \
            "$@"
        ;;
    launch|track)
        resolve_intrinsics_file
        if [[ ! -c "${camera_device}" ]]; then
            echo "Camera ${camera_device} is absent or is not a character device." >&2
            exit 2
        fi
        if [[ -z "${DISPLAY:-}" ]]; then
            echo "A desktop DISPLAY is required for the calibration GUIs." >&2
            exit 2
        fi
        print_camera_profile
        if [[ "${command}" == "track" ]]; then
            exec ros2 run teleop_fps_external_calibration apriltag_tf_tracker \
                --ros-args --params-file "${sampler_config}" \
                -p camera_device:="${camera_device}" \
                -p camera_frame:="${camera_frame}" \
                -p intrinsics_file:="${intrinsics_file}" \
                "$@"
        fi
        exec ros2 launch teleop_fps_external_calibration calibrate.launch.py \
            camera_device:="${camera_device}" \
            camera_frame:="${camera_frame}" \
            intrinsics_file:="${intrinsics_file}" \
            calibration_name:="${calibration_name}" \
            "$@"
        ;;
    plan)
        exec ros2 run teleop_fps_external_calibration confirmed_moveit_sampler \
            --ros-args --params-file "${sampler_config}" "$@"
        ;;
    sample)
        exec ros2 run teleop_fps_external_calibration confirmed_moveit_sampler \
            --execute --return-to-start \
            --ros-args --params-file "${sampler_config}" "$@"
        ;;
    publish)
        validate_camera_profile
        exec ros2 launch teleop_fps_external_calibration publish.launch.py \
            calibration_name:="${calibration_name}" "$@"
        ;;
    evaluate)
        validate_camera_profile
        exec ros2 launch teleop_fps_external_calibration evaluate.launch.py \
            calibration_name:="${calibration_name}" "$@"
        ;;
    status)
        echo "ROS nodes visible with FASTDDS_BUILTIN_TRANSPORTS=${FASTDDS_BUILTIN_TRANSPORTS}:"
        ros2 node list || true
        echo
        echo "Controller status:"
        ros2 control list_controllers || true
        ;;
    shell)
        exec bash --noprofile --norc
        ;;
    *)
        usage >&2
        exit 2
        ;;
esac
