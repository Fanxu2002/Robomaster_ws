#!/usr/bin/env bash
set -eo pipefail

WS="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
DISTRO="${1:-${ROS_DISTRO:-}}"

if [ -z "$DISTRO" ]; then
    AVAILABLE=()

    for d in humble jazzy; do
        if [ -f "/opt/ros/$d/setup.bash" ]; then
            AVAILABLE+=("$d")
        fi
    done

    if [ "${#AVAILABLE[@]}" -eq 1 ]; then
        DISTRO="${AVAILABLE[0]}"
    else
        echo "Please specify ROS2 humble or jazzy."
        exit 1
    fi
fi

echo "Selected ROS2 distribution: $DISTRO"


case "$DISTRO" in
    humble|jazzy) ;;
    *) echo "Supported ROS2 distributions: humble, jazzy"; exit 1 ;;
esac

if [ ! -f "/opt/ros/$DISTRO/setup.bash" ]; then
    echo "Please install ROS2 $DISTRO first."
    exit 1
fi

source "/opt/ros/$DISTRO/setup.bash"

export PYTHONNOUSERSITE=1

sudo apt update

sudo apt install -y \
    build-essential \
    cmake \
    git \
    pkg-config \
    python3-colcon-common-extensions \
    python3-rosdep \
    python3-numpy \
    python3-scipy \
    python3-yaml \
    libeigen3-dev \
    libpcl-dev \
    libtbb-dev \
    libfmt-dev \
    liblz4-dev \
    libboost-all-dev \
    libsuitesparse-dev

cp "$WS/src/livox_ros_driver2/package_ROS2.xml" \
   "$WS/src/livox_ros_driver2/package.xml"

if [ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]; then
    sudo rosdep init
fi

rosdep update

rosdep install \
    --from-paths "$WS/src" \
    --ignore-src \
    --rosdistro "$DISTRO" \
    -y

echo "[PASS] Dependencies installed."
