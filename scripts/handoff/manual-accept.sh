#!/bin/bash
# One-click live manual-control acceptance with visible windows (no web page):
#   - Stonefish 3D GUI window (swap/present enabled; no headless skip flags)
#   - RViz window on stage3_map (live clouds, 3D octomap voxels, planning volume, path, TF)
#   - OpenCV window: stereo pair (left | right) side by side
#   - keyboard teleop in this terminal (writes /manual/command directly)
#
# Windows need WSLg GPU redirection (titles must NOT contain "WARN:COPY MODE").
# If all windows were closed and the next launch shows COPY MODE, run
#   wsl --shutdown
# wait ~10 s, then start WSL again and relaunch this script.
#
# usage: manual-accept.sh [RUN_NAME] [DOMAIN] [extra runner args...]
#        B0_ACCEPT_NO_TELEOP=1 ...   # start windows only, skip keyboard teleop
#        B0_KEEP_RAW=1 ...           # keep evidence/phase3/<run>/raw (default: discard after exit)
#        B0_MANUAL_SECONDS=900 ...   # run length in sim seconds (default 600)
#        B0_FLS_BINS=1 ...           # opt-in tiled sonar rendering for the 10 Hz stereo trial
#        B0_ZUPT=0 ...               # disable native ZUPT (default 1: stationary VIO stability)
set -euo pipefail
cd ~/underwater-inspection-ros2
export DISPLAY="${DISPLAY:-:0}"
run="${1:-B0_live_opti_echo_omniscan3d_manual_accept_gui_01}"
domain="${2:-221}"
if [ "$#" -ge 2 ]; then shift 2; else shift "$#"; fi
extra=("$@")
out="evidence/phase3/$run"
work=/home/awei/underwater-inspection-ros2
vol="evidence/phase3/B0_live_opti_echo_omniscan3d_south_sweep_01_merged/planning_volume_measured.npz"
if [ ! -f "$vol" ]; then
  vol="evidence/phase3/B0_live_opti_echo_omniscan3d_blind_survey_05_measured_volume_01/planning_volume_measured.npz"
fi
if [ ! -f "$vol" ]; then echo "missing volume: $vol" >&2; exit 1; fi
if ! docker image inspect rov-b0:175 >/dev/null 2>&1 || ! docker image inspect rov-b0:rviz-humble >/dev/null 2>&1; then
  echo "missing docker images rov-b0:175 / rov-b0:rviz-humble" >&2; exit 1
fi
fls_args=()
if [ "${B0_FLS_BINS:-0}" = 1 ]; then
  shader=$(bash stage2/prepare_fls_bins.sh)
  fls_args=(-e B0_FLS_BINS=1 -v "$shader:$work/.local/stage2-sample-clock-fls/core-install/share/Stonefish/shaders/flsOutput.comp:ro")
fi
bash .local/fix_wsl_clock.sh >/dev/null 2>&1 || true
docker rm -f b0-echo-short b0-live-rviz b0-live-cam b0-manual-web >/dev/null 2>&1 || true
rm -rf "$out" "${out}_failed"
mkdir -p "$PWD/.local/manual-live"
rm -f .local/manual-live/auto .local/manual-live/goal .local/manual-live/state \
      .local/manual-live/command .local/manual-live/pending .local/manual-live/next.jpg \
      .local/manual-live/frame.jpg

gpu_args=(
  -e HOME=/tmp -e DISPLAY="$DISPLAY" -e QT_X11_NO_MITSHM=1
  -v /mnt/wslg/.X11-unix:/tmp/.X11-unix:ro
  --device /dev/dxg -v /usr/lib/wsl:/usr/lib/wsl:ro
  -v "$HOME/mesa25/usr/lib/x86_64-linux-gnu:/opt/mesa25:ro"
  -e LD_LIBRARY_PATH=/opt/mesa25:/usr/lib/wsl/lib
  -e LIBGL_DRIVERS_PATH=/opt/mesa25/dri
  -e GALLIUM_DRIVER=d3d12 -e MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA
)
dds_env=(
  -e ROS_DOMAIN_ID="$domain" -e ROS_LOCALHOST_ONLY=1
  -e RMW_IMPLEMENTATION=rmw_fastrtps_cpp
  -e FASTRTPS_DEFAULT_PROFILES_FILE=/work/stage1/config/fastdds.xml
)

# 1) Stonefish simulation with GUI presented (no STAGE1_SKIP_GL_SWAP/FLUSH)
docker run -d --rm --init --ipc=shareable --name b0-echo-short "${fls_args[@]}" \
  --shm-size=1g --user "$(id -u):$(id -g)" \
  -v "$PWD:$work" -w "$work" -e HOME=/tmp -e ROS_HOME=/tmp/ros \
  -e B0_ZUPT="${B0_ZUPT:-1}" \
  -e B0_MIN_RECORD="${B0_MIN_RECORD:-0}" \
  -e STAGE2_VIO_STATE_TRACE -e STAGE2_VIO_SOLVER_TRACE \
  -e DISPLAY="$DISPLAY" -e SDL_VIDEODRIVER=x11 \
  -v /mnt/wslg/.X11-unix:/tmp/.X11-unix:ro \
  --device /dev/dxg -v /usr/lib/wsl:/usr/lib/wsl:ro \
  -v "$HOME/mesa25/usr/lib/x86_64-linux-gnu:/opt/mesa25:ro" \
  -v "$PWD/.local/manual-live:/manual" \
  -e LD_LIBRARY_PATH=/opt/mesa25:/usr/lib/wsl/lib \
  -e LIBGL_DRIVERS_PATH=/opt/mesa25/dri \
  -e GALLIUM_DRIVER=d3d12 -e MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA \
  rov-b0:175 bash -lc "set -e
source /opt/ros/humble/setup.bash
source install/setup.bash
export STAGE1_BRIDGE_BUILD_ROOT=\"\$PWD/.local/stage2-sample-clock-fls\"
source stage1/bridge/setup.sh
export LD_LIBRARY_PATH=\"\$STAGE1_BRIDGE_BUILD_ROOT/core-install/lib:\$LD_LIBRARY_PATH\"
P=\"\$PWD/.local/stage3-humble/root\"
export PYTHONPATH=\"\$P/opt/ros/humble/lib/python3.10/site-packages:\$P/opt/ros/humble/local/lib/python3.10/dist-packages:\${PYTHONPATH:-}\"
export LD_LIBRARY_PATH=\"\$P/opt/ros/humble/lib:\$P/opt/ros/humble/lib/x86_64-linux-gnu:\$P/usr/lib/x86_64-linux-gnu:\$PWD/.local/stage2-svin2-acceptance/build:\$LD_LIBRARY_PATH\"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 PYTHONUNBUFFERED=1
python3 stage3/run_b0_live_opti_acoustic.py $out --domain $domain --sonar-profile echo_omniscan3d --octomap-raytracing --record-truth --manual --manual-seconds ${B0_MANUAL_SECONDS:-600} --blind-goal 7.0 0.2 --nav-volume $vol --global-map-backend sonar_graph --water-jerlov 0.10 --cpu-isolate ${extra[*]:-}" >/dev/null
if [ "${B0_KEEP_RAW:-0}" != 1 ]; then
  ( docker wait b0-echo-short >/dev/null 2>&1 || true; rm -rf "$PWD/$out/raw" ) >/dev/null 2>&1 &
fi
echo "sim started: $run (domain $domain); waiting for live state..."
ready=0
for _ in $(seq 1 120); do
  if [ -f .local/manual-live/frame.jpg ] && [ -f "$out/detour.npz" ] && \
     [ -f "$out/pilot.jsonl" ] && grep -q task_started "$out/pilot.jsonl" 2>/dev/null; then
    ready=1; break
  fi
  if ! docker inspect b0-echo-short >/dev/null 2>&1; then
    echo "sim container exited early; see $out/run.log" >&2; break
  fi
  sleep 1
done
[ "$ready" = 1 ] || echo "warning: live state not fully ready after wait; starting viewers anyway" >&2

# 2) RViz + TF relay in the sim container's network namespace
docker run -d --rm --name b0-live-rviz --network container:b0-echo-short --ipc container:b0-echo-short \
  --shm-size=512m --user "$(id -u):$(id -g)" \
  -v "$PWD:/work:ro" "${gpu_args[@]}" "${dds_env[@]}" \
  rov-b0:rviz-humble bash -c 'source /opt/ros/humble/setup.bash; python3 /work/scripts/handoff/live_tf_relay.py >/tmp/relay.log 2>&1 & rviz2 -d /work/stage3/config/live-accept-cloud.rviz >/tmp/rviz_cloud.log 2>&1 & rviz2 -d /work/stage3/config/live-accept-occupancy.rviz >/tmp/rviz_occ.log 2>&1 & wait' >/dev/null
docker cp -L /usr/lib/x86_64-linux-gnu/libXtst.so.6 b0-live-rviz:/tmp/libXtst.so.6 >/dev/null 2>&1 || true

# 3) Stereo (left | right) OpenCV window in the same network namespace
docker run -d --rm --name b0-live-cam --network container:b0-echo-short --ipc container:b0-echo-short \
  --shm-size=256m --user "$(id -u):$(id -g)" \
  -v "$PWD:/work:ro" "${gpu_args[@]}" "${dds_env[@]}" \
  rov-b0:175 bash -c 'source /opt/ros/humble/setup.bash; exec python3 /work/scripts/handoff/live_camera_view.py' >/dev/null

# 4) 3-D occupied voxels publisher (live octomap + static planning volume) inside sim container
if [ "${B0_OCTOMAP_VIEW:-1}" = 1 ]; then
docker exec -d b0-echo-short bash -lc 'cd /home/awei/underwater-inspection-ros2; source /opt/ros/humble/setup.bash; source install/setup.bash; P="$PWD/.local/stage3-humble/root"; export PYTHONPATH="$P/opt/ros/humble/lib/python3.10/site-packages:$P/opt/ros/humble/local/lib/python3.10/dist-packages:${PYTHONPATH:-}"; export LD_LIBRARY_PATH="$P/opt/ros/humble/lib:$P/opt/ros/humble/lib/x86_64-linux-gnu:$P/usr/lib/x86_64-linux-gnu:$LD_LIBRARY_PATH"; export ROS_DOMAIN_ID='"$domain"' ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_fastrtps_cpp FASTRTPS_DEFAULT_PROFILES_FILE=$PWD/stage1/config/fastdds.xml; python3 scripts/handoff/live_octomap_view.py > /tmp/octomap_view.log 2>&1'
fi

echo
echo "=== windows started ==="
echo "  Stonefish : 3D simulation window (WSLg)"
echo "  RViz x2   : live-accept-cloud.rviz (point clouds + path + TF)  |  live-accept-occupancy.rviz (3D occupancy grid cubes + path + TF)"
echo "  OpenCV    : B0 stereo (left | right)"
echo "manual range (from start): forward -0.6..+1.95 m, right -0.7..+0.7 m, up/down -0.65..+0.45 m"
echo "stop all  : docker rm -f b0-echo-short b0-live-rviz b0-live-cam"
echo
if [ "${B0_ACCEPT_NO_TELEOP:-0}" = 1 ] || [ ! -t 0 ]; then
  echo "仿真运行中；保持本终端打开（Ctrl+C 结束并关闭窗口）"
  trap 'docker rm -f b0-echo-short b0-live-rviz b0-live-cam >/dev/null 2>&1 || true; exit 0' INT TERM
  docker wait b0-echo-short >/dev/null 2>&1 || true
else
  python3 scripts/handoff/live_manual_teleop.py
fi
