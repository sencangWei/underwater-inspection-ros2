#!/usr/bin/env bash
set -eo pipefail
here=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
root=$(realpath "$here/../..")
cd "$root"
source "$here/setup.sh"
export ROS_DOMAIN_ID=${STAGE1_BRIDGE_SATURATION_DOMAIN:-198}
export ROS_LOCALHOST_ONLY=1
export PYTHONPYCACHEPREFIX=${TMPDIR:-/tmp}/stage1-bridge-pyc
tmp=$(mktemp -d "$STAGE1_BRIDGE_BUILD_ROOT/saturation-XXXXXX")
export ROS_LOG_DIR="$tmp/ros"
mkdir "$ROS_LOG_DIR"
printf 'Saturation evidence: %s\n' "$tmp"
python3 stage1/tools/render_case.py B0 "$tmp/config"
# Only the temporary rig is fixed and omits sensors that require a GL context.
sed -i '/<sensor.*type="camera">/,/<\/sensor>/d; /<sensor.*type="msis"/,/<\/sensor>/d; s/<robot \(.*\)fixed="false"/<robot \1fixed="true"/' "$tmp/config/robot.scn"
bridge=$(ros2 pkg prefix stonefish_ros2)
"$bridge/lib/stonefish_ros2/stonefish_simulator_nogpu" \
    "$root/install/share/stonefish_description" "$tmp/config/world.scn" 100.0 \
    --ros-args -r __ns:=/stage1_bridge_saturation > "$tmp/physics.log" 2>&1 &
sim_pid=$!
stop_sim() {
    if [ -n "$sim_pid" ]; then
        kill -INT "$sim_pid" 2>/dev/null || true
        local code=0
        wait "$sim_pid" || code=$?
        sim_pid=
        printf '{"simulator_exit":%s}\n' "$code" | tee "$tmp/process-exit.json"
        return "$code"
    fi
}
trap stop_sim EXIT
python3 "$here/measure_saturation.py" "$tmp" | tee "$tmp/summary.json"
stop_sim
