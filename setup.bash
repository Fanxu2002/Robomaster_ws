#!/usr/bin/env bash

_ROBOMASTER_WS="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

if [ ! -f "$_ROBOMASTER_WS/install/setup.bash" ]; then
    echo "Please run build.sh first."
    return 1
fi

_ROBOMASTER_DISTRO="$(cat "$_ROBOMASTER_WS/.build_ros_distro")"

source "/opt/ros/$_ROBOMASTER_DISTRO/setup.bash"

export PYTHONNOUSERSITE=1

export LD_LIBRARY_PATH="$_ROBOMASTER_WS/.livox_sdk/install/lib:${LD_LIBRARY_PATH:-}"

source "$_ROBOMASTER_WS/install/setup.bash"

echo "Robomaster_ws loaded: $_ROBOMASTER_DISTRO"

unset _ROBOMASTER_WS
unset _ROBOMASTER_DISTRO
