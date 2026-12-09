#!/usr/bin/env bash
set -eo pipefail
here=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
root=$(realpath "$here/../..")
cd "$root"
source "$here/setup.sh"
export ROS_DOMAIN_ID=${STAGE1_BRIDGE_SMOKE_DOMAIN:-197}
export ROS_LOCALHOST_ONLY=1
export PYTHONPYCACHEPREFIX=${TMPDIR:-/tmp}/stage1-bridge-pyc
tmp=$(mktemp -d "$STAGE1_BRIDGE_BUILD_ROOT/headless-smoke-XXXXXX")
export ROS_LOG_DIR="$tmp/ros"
mkdir "$ROS_LOG_DIR"
printf 'Smoke evidence: %s\n' "$tmp"
python3 stage1/tools/render_case.py B0 "$tmp/config" --wake
# Core 1.6 intentionally aborts when a vision sensor is constructed in
# ConsoleSimulationApp. Keep scalar sensors and all actuators in this fixture.
sed -i '/<sensor.*type="camera">/,/<\/sensor>/d; /<sensor.*type="msis"/,/<\/sensor>/d' "$tmp/config/robot.scn"
bridge=$(ros2 pkg prefix stonefish_ros2)
sim_pid= wake_pid=
cleanup() {
    for pid in "$wake_pid" "$sim_pid"; do
        if [ -n "$pid" ] && kill -0 "$pid" 2>/dev/null; then
            kill -INT "$pid" 2>/dev/null || true
        fi
    done
    wait "$wake_pid" "$sim_pid" 2>/dev/null || true
}
trap cleanup EXIT
"$bridge/lib/stonefish_ros2/stonefish_simulator_nogpu" \
    "$root/install/share/stonefish_description" "$tmp/config/world.scn" 100.0 \
    --ros-args -r __ns:=/stage1_bridge_smoke > "$tmp/physics.log" 2>&1 &
sim_pid=$!
python3 "$here/wake_node.py" --robot "$tmp/config/robot.scn" --enabled --noise 0 > "$tmp/wake.log" 2>&1 &
wake_pid=$!
python3 "$here/smoke_headless.py" | tee "$tmp/summary.json"
kill -INT "$wake_pid" "$sim_pid" 2>/dev/null || true
wake_exit=0
sim_exit=0
wait "$wake_pid" || wake_exit=$?
wait "$sim_pid" || sim_exit=$?
printf '{"wake_exit":%s,"simulator_exit":%s}\n' "$wake_exit" "$sim_exit" | tee "$tmp/process-exit.json"
wake_pid= sim_pid=
test "$wake_exit" -eq 0 && test "$sim_exit" -eq 0
