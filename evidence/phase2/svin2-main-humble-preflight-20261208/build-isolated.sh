#!/usr/bin/env bash
# Rebuild the recorded, workspace-local Humble estimator lane.
# Requires the verified BRISK and METIS headers described in README.md.
set -eo pipefail
here=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
repo=$(realpath "$here/../../..")
work="$repo/.local/stage2-svin2-main"
revision=ad23a533a438c997d5267ccb6c338198b8af95b9
brisk_revision=1ef8b42a5c2fdd0e0c976f3ab7b179806381f570
metis=/usr/lib/x86_64-linux-gnu/libmetis.so.5.1.0
test "$(git -C "$work/src/SVIn" rev-parse HEAD)" = "$revision"
test "$(git -C "$work/deps/ethz-brisk" rev-parse HEAD)" = "$brisk_revision"
test -r "$work/deps/ethz-brisk-install/lib/cmake/brisk/briskConfig.cmake"
test -r "$work/deps/metis/usr/include/metis.h"
test -r "$metis"
git -C "$work/src/SVIn" apply --reverse --check "$here/brisk-cmake-compat.patch"
source /opt/ros/humble/setup.bash
export CMAKE_BUILD_PARALLEL_LEVEL=4 MAKEFLAGS=-j4 GIT_TERMINAL_PROMPT=0
cd "$work"
colcon --log-base "$work/log-brisk-ethz-compat" build --base-paths "$work/src" \
    --build-base "$work/build-vendored-apps-metis-link" \
    --install-base "$work/install-vendored-apps-metis-link" \
    --packages-select okvis_ros --event-handlers console_direct+ --cmake-args \
    -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF -DBUILD_APPS=ON \
    -DUSE_SYSTEM_CERES=OFF -DUSE_SYSTEM_BRISK=ON \
    "-Dbrisk_DIR=$work/deps/ethz-brisk-install/lib/cmake/brisk" -DN_CORES=4 \
    "-DMETIS_INCLUDE_DIR=$work/deps/metis/usr/include" \
    "-DMETIS_LIBRARY_RELEASE=$metis" "-DMETIS_LIBRARY=$metis" \
    -DCXSPARSE_INCLUDE_DIR=/usr/include/suitesparse -DCMAKE_EXPORT_NO_PACKAGE_REGISTRY=ON
