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

JOBS="${2:-2}"

exec env -i \
    HOME="$HOME" \
    USER="$USER" \
    PATH="/usr/bin:/bin:/usr/local/bin" \
    LANG=C.UTF-8 \
    PYTHONNOUSERSITE=1 \
    bash --noprofile --norc -s -- "$WS" "$DISTRO" "$JOBS" <<'BUILD'

set -eo pipefail

WS="$1"
DISTRO="$2"
JOBS="$3"

case "$DISTRO" in
    humble|jazzy) ;;
    *) echo "Unsupported ROS2 distribution"; exit 1 ;;
esac

source "/opt/ros/$DISTRO/setup.bash"

cd "$WS"

if [ -f .build_ros_distro ] &&
   [ "$(cat .build_ros_distro)" != "$DISTRO" ]; then
    echo "Existing build uses another ROS2 distribution."
    echo "Move the old build/install/log directories first."
    exit 1
fi

echo "$DISTRO" > .build_ros_distro

SDK="$WS/.livox_sdk/install"
DRIVER="$WS/src/livox_ros_driver2"

echo "========== BUILD LIVOX SDK =========="

cmake \
    -S "$WS/dependencies/Livox-SDK2" \
    -B "$WS/.livox_sdk/build" \
    -DCMAKE_BUILD_TYPE=Release \
    -DCMAKE_INSTALL_PREFIX="$SDK"

cmake --build "$WS/.livox_sdk/build" --parallel "$JOBS"
cmake --install "$WS/.livox_sdk/build"

echo "========== PREPARE ROS2 DRIVER =========="

cp "$DRIVER/package_ROS2.xml" "$DRIVER/package.xml"

mkdir -p "$DRIVER/launch"
cp -a "$DRIVER/launch_ROS2/." "$DRIVER/launch/"

export LD_LIBRARY_PATH="$SDK/lib:${LD_LIBRARY_PATH:-}"
export CMAKE_BUILD_PARALLEL_LEVEL="$JOBS"

echo "========== BUILD WORKSPACE =========="

colcon build \
    --base-paths src \
    --executor sequential \
    --packages-up-to slam \
    --cmake-args \
        -DCMAKE_BUILD_TYPE=Release \
        -DROS_EDITION=ROS2 \
        -DDISTRO_ROS="$DISTRO" \
        -DBUILD_TESTING=OFF \
        -DLIVOX_LIDAR_SDK_LIBRARY:FILEPATH="$SDK/lib/liblivox_lidar_sdk_shared.so" \
        -DLIVOX_LIDAR_SDK_INCLUDE_DIR:PATH="$SDK/include" \
        -DSLAM_ENABLE_CUDA=OFF \
        -DSLAM_NATIVE_OPTIMIZATION=OFF

source "$WS/install/setup.bash"

ros2 pkg prefix livox_ros_driver2
ros2 pkg prefix slam
ros2 pkg executables slam

echo "[PASS] Robomaster_ws build completed."

BUILD
