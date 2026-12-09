#!/usr/bin/env bash
# Build the Step 2-0 opt-in bridge separately from the Stage 1 installation.
set -eo pipefail
root=$(realpath "$(dirname -- "${BASH_SOURCE[0]}")/..")
base=$(realpath -m "${STAGE2_STAGE1_BUILD_ROOT:-$root/.local/stage1-bridge-16-stereo}")
lane=$(realpath -m "${STAGE2_SAMPLE_CLOCK_BUILD_ROOT:-$root/.local/stage2-sample-clock}")
patch="$root/stage2/patches/stonefish-1.6-sample-clock.patch"
jobs="${STAGE2_BUILD_JOBS:-8}"
if [[ "$lane" == "$base" || "$lane" == "$base/"* || "$base" == "$lane/"* ]]; then
    printf 'Choose a Step 2-0 build root separate from the Stage 1 directory.\n' >&2
    exit 1
fi
for component in core-source bridge-source; do
    source_dir="$base/$component"
    target="$lane/$component"
    test -f "$source_dir/.stage1-revision"
    if [[ ! -e "$target" ]]; then
        mkdir -p "$target"
        cp -a --reflink=auto "$source_dir/." "$target/"
    fi
    cmp "$source_dir/.stage1-revision" "$target/.stage1-revision"
done
if ! git -C "$lane" apply --reverse --check "$patch" 2>/dev/null; then
    git -C "$lane" apply --check "$patch"
    git -C "$lane" apply "$patch"
fi

cmake -S "$lane/core-source" -B "$lane/core-build" \
    "-DCMAKE_INSTALL_PREFIX=$lane/core-install" -DBUILD_TESTS=OFF
cmake --build "$lane/core-build" --parallel "$jobs"
cmake --install "$lane/core-build"

source /opt/ros/humble/setup.bash
export MAKEFLAGS="-j$jobs"
colcon --log-base "$lane/bridge-log" build --base-paths "$lane/bridge-source" \
    --build-base "$lane/bridge-build" --install-base "$lane/bridge-install" --merge-install \
    --packages-select stonefish_ros2 --cmake-args -DBUILD_TESTING=OFF \
    "-DStonefish_DIR=$lane/core-install/lib/cmake/Stonefish"
