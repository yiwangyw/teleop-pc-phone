#!/usr/bin/env bash
set -euo pipefail

expected_env="teleop_fps_py312"
ros_setup="/opt/ros/jazzy/setup.bash"
script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
project_dir="$(cd -- "${script_dir}/.." && pwd)"

if [[ "${CONDA_DEFAULT_ENV:-}" != "${expected_env}" ]]; then
  echo "Activate the ${expected_env} Conda environment first." >&2
  echo "  conda activate ${expected_env}" >&2
  exit 2
fi
if [[ ! -r "${ros_setup}" ]]; then
  echo "ROS 2 Jazzy setup was not found at ${ros_setup}." >&2
  exit 2
fi
if [[ ! -x "${CONDA_PREFIX}/bin/python" ]]; then
  echo "The active Conda environment has no Python executable." >&2
  exit 2
fi

set +u
# shellcheck disable=SC1090
source "${ros_setup}"
set -u

# Ubuntu installs the colcon modules under dist-packages. Put the Conda
# site-packages first so setup.py and every generated ROS executable use the
# active environment's Python and setuptools.
conda_site="${CONDA_PREFIX}/lib/python3.12/site-packages"
export PYTHONPATH="${conda_site}:/usr/lib/python3/dist-packages${PYTHONPATH:+:${PYTHONPATH}}"

"${project_dir}/scripts/prepare_handeye.sh"
cd "${project_dir}/ros2_ws"
"${CONDA_PREFIX}/bin/python" /usr/bin/colcon \
  --log-base log_conda \
  build \
  --base-paths src ../calibration/external ../.deps/easy_handeye2 \
  --build-base build_conda \
  --install-base install \
  --cmake-args -DPython3_EXECUTABLE="${CONDA_PREFIX}/bin/python"

launcher="${project_dir}/ros2_ws/install/multiview_teleop/lib/multiview_teleop/multiview_teleop"
expected_shebang="#!${CONDA_PREFIX}/bin/python"
actual_shebang="$(head -n 1 "${launcher}")"
if [[ "${actual_shebang}" != "${expected_shebang}" ]]; then
  echo "Unexpected GUI interpreter: ${actual_shebang}" >&2
  exit 1
fi

echo "Built all ROS workspace packages with ${CONDA_PREFIX}/bin/python."
echo "Run: source ${project_dir}/ros2_ws/install/setup.bash"
