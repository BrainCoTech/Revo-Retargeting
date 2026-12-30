#!/usr/bin/env bash
# Ubuntu 22.04 with the ROS 2 Humble apt source configured.
set -euo pipefail
source /etc/os-release
if [[ $ID != ubuntu || $VERSION_ID != 22.04 || $(dpkg --print-architecture) != amd64 ]]; then
    echo 'Requires Ubuntu 22.04 amd64' >&2
    exit 1
fi
admin=()
if (( EUID )); then admin=(sudo); fi
"${admin[@]}" apt-get update
"${admin[@]}" apt-get install -y --no-install-recommends \
    ros-humble-ros-core ros-humble-controller-manager ros-humble-ros2controlcli \
    ros-humble-joint-state-broadcaster ros-humble-forward-command-controller \
    ros-humble-joint-trajectory-controller ros-humble-robot-state-publisher \
    ros-humble-xacro ros-humble-urdfdom-py ros-humble-rmw-fastrtps-cpp \
    python3-venv python3-tk python3-serial python3-yaml python3-pil.imagetk \
    libusb-1.0-0 libudev1 libncurses6 libgl1-mesa-dri libgl1 libegl1 libglfw3 \
    libxrender1 libxt6 libsm6 fonts-noto-cjk xvfb xauth x11-utils procps
