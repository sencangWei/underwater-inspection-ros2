#!/usr/bin/env bash
set -eo pipefail
here=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
repo=$(realpath "$here/../../..")
source "$repo/scripts/env.sh"
export STAGE1_BRIDGE_BUILD_ROOT="$repo/.local/stage2-sample-clock"
source "$repo/stage1/bridge/setup.sh"
export MESA_LOADER_DRIVER_OVERRIDE=iris
exec python3 "$here/run_comparison.py" "$@"
