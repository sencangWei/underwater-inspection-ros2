#!/usr/bin/env bash
set -eo pipefail
here=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
root=$(realpath "$here/../..")
base="${STAGE1_BRIDGE_BUILD_ROOT:-$root/.local/stage1-bridge-16-stereo}"
jobs="${STAGE1_BUILD_JOBS:-8}"
core_src="${STAGE1_STONEFISH_SOURCE:-/home/awei/stonefish}"
ros_src="${STAGE1_STONEFISH_ROS_SOURCE:-/home/awei/ros2_ws/src/stonefish_ros2}"
core_rev=e296941d93939f5a37bea6d7483da18b38f5be30
ros_rev=96f0cbbd28622b2fc4064702e4f5eebaf2ad310d

install_source() (
    local repo=$1 revision=$2 dest=$3
    shift 3
    if [ ! -f "$dest/.stage1-revision" ]; then
        if [ -e "$dest" ]; then
            printf 'Refusing to replace partial source %s. Choose a new STAGE1_BRIDGE_BUILD_ROOT.\n' "$dest" >&2
            return 1
        fi
        git -C "$repo" cat-file -e "$revision^{commit}"
        mkdir -p "$dest"
        git -C "$repo" archive "$revision" | tar -x -C "$dest"
        # An archive nested in this repository must not inherit its Git prefix.
        git -C "$dest" init -q
        printf '%s\n' "$revision" > "$dest/.stage1-revision"
    fi
    test "$(cat "$dest/.stage1-revision")" = "$revision"
    # Later patches can change earlier patches' context. Check the already
    # installed prefix by reversing the stack on a disposable copy, newest first.
    local -a patches=("$@")
    local probe installed=0 index patch
    probe=$(mktemp -d "${dest}.patchcheck.XXXXXX")
    trap 'rm -rf -- "$probe"' EXIT
    cp -a --reflink=auto "$dest/." "$probe/"
    for ((index=${#patches[@]}-1; index>=0; --index)); do
        patch="$here/patches/${patches[index]}"
        if git -C "$probe" apply --check --reverse "$patch" 2>/dev/null; then
            git -C "$probe" apply --reverse "$patch"
            if (( installed == 0 )); then installed=$((index+1)); fi
        elif (( installed != 0 )); then
            printf 'Cannot verify the installed patch stack in %s at %s.\n' "$dest" "$patch" >&2
            return 1
        fi
    done
    for patch in "${patches[@]}"; do
        git -C "$probe" apply "$here/patches/$patch"
    done
    for patch in "${patches[@]:installed}"; do
        git -C "$dest" apply "$here/patches/$patch"
    done
)

install_source "$core_src" "$core_rev" "$base/core-source" stonefish-1.6-render-isolation.patch stonefish-1.6-contact-move.patch stonefish-1.6-preview-zh.patch stonefish-1.6-graphics-timing.patch stonefish-1.6-stereo-capture.patch stonefish-1.6-camera-native-rgba.patch stonefish-1.6-sonar-update-handoff.patch stonefish-1.6-msis-external-preview.patch stonefish-1.6-msis-async-readback.patch stonefish-1.6-msis-stage-profile.patch stonefish-1.6-stereo-readback-isolation.patch stonefish-1.6-spectator-present-rate.patch
install_source "$ros_src" "$ros_rev" "$base/bridge-source" stonefish-ros2-1.6-humble-event-time.patch stonefish-ros2-1.6-pwm-isolation.patch stonefish-ros2-1.6-shutdown.patch stonefish-ros2-1.6-uniform-current-handoff.patch stonefish-ros2-1.6-stereo-pair.patch stonefish-ros2-1.6-capture-only.patch stonefish-ros2-1.6-msis-external-preview.patch stonefish-ros2-1.6-msis-sample-metadata.patch

cmake -S "$base/core-source" -B "$base/core-build" \
    -DCMAKE_INSTALL_PREFIX="$base/core-install" -DBUILD_TESTS=OFF
cmake --build "$base/core-build" --parallel "$jobs"
cmake --install "$base/core-build"

source /opt/ros/humble/setup.bash
export MAKEFLAGS="-j$jobs"
colcon --log-base "$base/bridge-log" build --base-paths "$base/bridge-source" \
    --build-base "$base/bridge-build" --install-base "$base/bridge-install" \
    --merge-install --packages-select stonefish_ros2 \
    --cmake-args -DBUILD_TESTING=OFF "-DStonefish_DIR=$base/core-install/lib/cmake/Stonefish"
