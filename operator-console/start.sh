#!/usr/bin/env bash
set -eo pipefail
app="${REVO_ROOT:-/opt/brainco}/robots/revoarm_teleoperation"
venv="${REVO_VENV:-/opt/revo3/venv}"
here=$(cd "$(dirname "$0")" && pwd)
export PYTHONNOUSERSITE=1 PYTHONDONTWRITEBYTECODE=1 ROS_LOCALHOST_ONLY=1
export PYTHONPATH="$venv/lib/python3.10/site-packages"
export PATH="$venv/bin:/opt/ros/humble/bin:/usr/bin:/bin"
source "$app/revoarm_hardware/Revoarm_ws/install/setup.bash"
cd "$app/operator_console"
if [[ $1 == calibrate ]]; then
    exec ros2 run manus_ros2 manus_calibration_tool --side "$2"
fi
if [[ $1 == check ]]; then
    work=$(mktemp -d)
    trap 'rm -rf "$work"' EXIT
    export OPERATOR_CONSOLE_DATA_DIR="$work" ROS_LOG_DIR="$work/ros" ROS_DOMAIN_ID=93
    export OPERATOR_CONSOLE_SIM=1
    unset OPERATOR_CONSOLE_CONFIG REVO3_VECTOR_CALIBRATION_HOME
    python3 run_console.py --show-paths
    if ! xvfb-run -a python3 "$here/smoke.py" >"$work/check.log" 2>&1; then
        cat "$work/check.log" >&2
        exit 1
    fi
    tail -n 1 "$work/check.log"
    exit
fi
export OPERATOR_CONSOLE_DATA_DIR="$HOME/.brainco/operator_console"
export OPERATOR_CONSOLE_CONFIG="$OPERATOR_CONSOLE_DATA_DIR/params/operator_console.json"
mkdir -p "$OPERATOR_CONSOLE_DATA_DIR/params"
cp -n params/operator_console.json "$OPERATOR_CONSOLE_CONFIG"
exec python3 run_console.py
