#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
export PYTHONPATH="${CONDA_PREFIX:?Activate the host environment}/lib/python3.12/site-packages:/usr/lib/python3/dist-packages:${PYTHONPATH:-}"
unset TELEOP_ROOT
export PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 QT_QPA_PLATFORM=offscreen
export ROS_AUTOMATIC_DISCOVERY_RANGE=OFF ROS_DOMAIN_ID=183
export ROS_LOG_DIR="$PWD/ros2_ws/log/tests"
python scripts/check_install.py
xacro ros2_ws/src/ezgripper_description/urdf/ur3e_ezgripper.urdf.xacro name:=ur3e >/dev/null
xacro ros2_ws/src/ezgripper_description/srdf/ur3e_ezgripper.srdf.xacro name:=ur3e >/dev/null
for package in ros2_ws/src/* calibration/external; do
    if [[ -f "$package/setup.py" ]]; then
        export PYTHONPATH="$PWD/$package:$PYTHONPATH"
    fi
done

# Run packages individually because some have tests with the same basename.
for suite in ros2_ws/src/*/test ros2_ws/src/*/tests calibration/external/test; do
    python -m pytest -q "$suite" "$@"
done
