#!/usr/bin/env bash
# Source in the same shell that runs the near-sea simulator.
stage1_bridge_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
stage1_bridge_repo=$(realpath "$stage1_bridge_dir/../..")
stage1_bridge_prefix="${STAGE1_BRIDGE_BUILD_ROOT:-$stage1_bridge_repo/.local/stage1-bridge-16-stereo}"
if [ ! -f "$stage1_bridge_prefix/bridge-install/local_setup.bash" ]; then
    printf 'Stage 1 bridge is not built at %s. Run stage1/bridge/build.sh first.\n' "$stage1_bridge_prefix" >&2
    return 1
fi
source /opt/ros/humble/setup.bash
source "$stage1_bridge_prefix/bridge-install/local_setup.bash"
export STAGE1_BRIDGE_BUILD_ROOT="$stage1_bridge_prefix"
export LD_LIBRARY_PATH="$stage1_bridge_prefix/core-install/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
