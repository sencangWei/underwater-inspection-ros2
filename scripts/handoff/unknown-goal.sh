#!/bin/bash
# WSL, Stonefish 1x. Usage: bash scripts/handoff/unknown-goal.sh [--checked-launch] X Y [seconds]
set -euo pipefail
cd "$(dirname "$0")/../.."
mode=unknown_goal
extra=
if [[ ${1:-} == --checked-launch ]]; then
  mode=checked_launch
  extra=--checked-launch
  shift
fi
if (( $# < 2 || $# > 3 )); then echo "usage: $0 [--checked-launch] X Y [seconds]" >&2; exit 2; fi
run="B0_live_opti_echo_omniscan3d_${mode}_$(date +%Y%m%d_%H%M%S)"
out="evidence/phase3/$run"
bus="$PWD/.local/$run"
work=/home/awei/underwater-inspection-ros2
shader=$(bash stage2/prepare_fls_bins.sh)
mkdir "$bus"
echo "$out"
sim=$(docker run -d --rm --init --network none --name b0-echo-short \
  -e B0_FLS_BINS=1 -v "$shader:$work/.local/stage2-sample-clock-fls/core-install/share/Stonefish/shaders/flsOutput.comp:ro" \
  --shm-size=1g --user "$(id -u):$(id -g)" \
  -v "$PWD:$work" -w "$work" -e HOME=/tmp -e ROS_HOME=/tmp/ros \
  -e DISPLAY="${DISPLAY:-:0}" -e SDL_VIDEODRIVER=x11 \
  -v /mnt/wslg/.X11-unix:/tmp/.X11-unix:ro \
  --device /dev/dxg -v /usr/lib/wsl:/usr/lib/wsl:ro \
  -v "$HOME/mesa25/usr/lib/x86_64-linux-gnu:/opt/mesa25:ro" \
  -e B0_MIN_RECORD=1 -v "$bus:/manual" \
  -e LD_LIBRARY_PATH=/opt/mesa25:/usr/lib/wsl/lib \
  -e LIBGL_DRIVERS_PATH=/opt/mesa25/dri \
  -e GALLIUM_DRIVER=d3d12 -e STAGE1_SKIP_GL_FLUSH=1 -e STAGE1_SKIP_GL_SWAP=1 \
  -e MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA rov-b0:175 bash -lc '
set -e
source /opt/ros/humble/setup.bash
source install/setup.bash
export STAGE1_BRIDGE_BUILD_ROOT="$PWD/.local/stage2-sample-clock-fls"
source stage1/bridge/setup.sh
P="$PWD/.local/stage3-humble/root"
export PYTHONPATH="$P/opt/ros/humble/lib/python3.10/site-packages:$P/opt/ros/humble/local/lib/python3.10/dist-packages:${PYTHONPATH:-}"
export LD_LIBRARY_PATH="$P/opt/ros/humble/lib:$P/opt/ros/humble/lib/x86_64-linux-gnu:$P/usr/lib/x86_64-linux-gnu:$PWD/.local/stage2-svin2-acceptance/build:$STAGE1_BRIDGE_BUILD_ROOT/core-install/lib:$LD_LIBRARY_PATH"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 PYTHONUNBUFFERED=1
exec python3 stage3/run_b0_live_opti_acoustic.py "$1" --domain 226 --cpu-isolate --sonar-profile echo_omniscan3d \
  --octomap-raytracing --record-truth --crate-texture-control --unknown-goal "$2" "$3" --nav-seconds "$4" ${5:+"$5"}
' unknown "$out" "$1" "$2" "${3:-180}" "$extra")
web=
cleanup() {
  if [[ -n "$web" ]]; then docker stop -t 1 "$web" >/dev/null 2>&1 || true; fi
  docker stop -t 5 "$sim" >/dev/null 2>&1 || true
}
trap cleanup EXIT
until [[ -s "$out/unknown_state.json" ]]; do
  docker inspect "$sim" >/dev/null || exit 1
  sleep 1
done
web=$(docker run --rm -d --name b0-manual-web --network host --user "$(id -u):$(id -g)" \
  -v "$PWD:/work:ro" -v "$bus:/manual" -w /work/stage3 -e HOME=/tmp \
  rov-b0:175 python3 manual_web.py "/work/$out")
echo "http://127.0.0.1:18753  (stage3_odom)"
code=$(docker wait "$sim")
exit "$code"
