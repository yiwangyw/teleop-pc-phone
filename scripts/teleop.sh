#!/usr/bin/env bash
set -euo pipefail

repository_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
ros_setup="/opt/ros/jazzy/setup.bash"
workspace_setup="${repository_root}/ros2_ws/install/setup.bash"
runtime_home="${repository_root}/calibration/android_phone/runtime_home"
intrinsic_photos="${repository_root}/calibration/android_phone/intrinsic_photos"
intrinsic_output="${repository_root}/calibration/android_phone"
sampler_config="${repository_root}/ros2_ws/install/teleop_fps_external_calibration/share/teleop_fps_external_calibration/config/external_camera.yaml"

usage() {
    echo "Usage: $0 {build|test|driver|pc|phone|intrinsics|solve-intrinsics|calibrate|plan|sample|status|shell}" >&2
}

if [[ "${CONDA_DEFAULT_ENV:-}" != "teleop_fps_py312" ]]; then
    if ! command -v conda >/dev/null 2>&1; then
        echo "conda is required" >&2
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

case "${command}" in
    build) exec "${repository_root}/scripts/build_ros2_conda.sh" "$@" ;;
    test) exec "${repository_root}/scripts/test_host.sh" "$@" ;;
esac
if [[ ! -r "${workspace_setup}" ]]; then
    echo "Run scripts/teleop.sh build first." >&2
    exit 2
fi
if [[ ! -r "${ros_setup}" ]]; then
    echo "System ROS 2 Jazzy is missing at ${ros_setup}" >&2
    exit 2
fi
set +u
# shellcheck disable=SC1090
source "${ros_setup}"
# shellcheck disable=SC1090
source "${workspace_setup}"
set -u

# ROS GUI packages come from Ubuntu's dist-packages, while the application and
# generated ROS entry points use the Conda interpreter. Keep Conda packages
# first, but expose the system PyQt5 binding required by rqt_gui.
conda_site="${CONDA_PREFIX}/lib/python3.12/site-packages"
export PYTHONPATH="${conda_site}:/usr/lib/python3/dist-packages${PYTHONPATH:+:${PYTHONPATH}}"
export FASTDDS_BUILTIN_TRANSPORTS="${FASTDDS_BUILTIN_TRANSPORTS:-UDPv4}"

case "${command}" in
    pc)
        exec ros2 launch multiview_teleop multiview_teleop.launch.py "$@"
        ;;
    driver)
        exec ros2 launch ezgripper_ros2 ur3e_ezgripper.launch.py "$@"
        ;;
    intrinsics)
        mkdir -p "${intrinsic_photos}"
        exec ros2 launch android_moba_teleop android_phone_intrinsics_capture.launch.py "$@"
        ;;
    solve-intrinsics)
        mkdir -p "${intrinsic_output}"
        exec python "${repository_root}/calibration/intrinsic/calibrate_camera.py" \
            --photos "${intrinsic_photos}" \
            --output "${intrinsic_output}" \
            --yaml-name android_phone_intrinsics.yaml \
            --auto-image-size "$@"
        ;;
    calibrate)
        export HOME="${runtime_home}"
        export ROS_HOME="${runtime_home}/.ros"
        export XDG_CONFIG_HOME="${runtime_home}/.config"
        mkdir -p "${HOME}" "${ROS_HOME}" "${XDG_CONFIG_HOME}" \
            "${HOME}/.ros2/easy_handeye2"
        exec ros2 launch android_moba_teleop android_phone_calibration.launch.py "$@"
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
    phone)
        exec ros2 launch android_moba_teleop android_moba_teleop.launch.py "$@"
        ;;
    status)
        ros2 node list
        ros2 control list_controllers
        ;;
    shell)
        exec bash --noprofile --norc
        ;;
    *)
        usage
        exit 2
        ;;
esac
