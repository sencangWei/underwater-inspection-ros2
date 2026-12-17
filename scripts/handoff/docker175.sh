#!/usr/bin/env bash
# Ubuntu x86_64 desktop host, ROS Humble in a Jammy container.
set -euo pipefail
cd "$(dirname "$0")/../.."
image=rov-b0:175
work=/home/awei/underwater-inspection-ros2
if [[ $(uname -m) != x86_64 ]]; then
  echo 'The pinned SVIn2 binaries require amd64. Jetson needs an ARM build.' >&2; exit 1
fi
if [[ ${1:-} == build ]]; then
  exec docker build -t "$image" - <scripts/handoff/Dockerfile
fi
docker image inspect "$image" >/dev/null 2>&1 || bash scripts/handoff/docker175.sh build
args=(--rm --init --network none --shm-size=1g --user "$(id -u):$(id -g)"
      --volume "$PWD:$work" --workdir "$work" --env HOME=/tmp --env ROS_HOME=/tmp/ros)
case "${1:---check}" in
  score)
    docker run "${args[@]}" "$image" bash scripts/handoff/score175.sh "${2:-reference}"
    exit ;;
  --check|[0-9]*) ;;
  *) echo 'Usage: docker175.sh [build|--check|RUN_NUMBER|score reference|score RUN_NUMBER]' >&2; exit 2 ;;
esac
: "${DISPLAY:?Run from the graphical desktop with X11 or XWayland}"
cookie=$(mktemp)
trap 'rm -f -- "$cookie"' EXIT
xauth nlist "$DISPLAY" | sed 's/^..../ffff/' | xauth -f "$cookie" nmerge -
[[ -s "$cookie" ]] || { echo 'Missing X11 authentication cookie' >&2; exit 1; }
args+=(--env B0_DETOUR_OFFSET --env DISPLAY --env XAUTHORITY=/tmp/rov.xauth --env SDL_VIDEODRIVER=x11
       --volume "$cookie:/tmp/rov.xauth:ro" --volume /tmp/.X11-unix:/tmp/.X11-unix:ro)
if [[ ${B0_GPU:-dri} == nvidia ]]; then
  args+=(--gpus all --env "NVIDIA_DRIVER_CAPABILITIES=graphics,display,utility,compute"
         --env __NV_PRIME_RENDER_OFFLOAD=1 --env __GLX_VENDOR_LIBRARY_NAME=nvidia)
else
  [[ -d /dev/dri ]] || { echo 'No /dev/dri. For NVIDIA use B0_GPU=nvidia.' >&2; exit 1; }
  args+=(--device /dev/dri)
  for device in /dev/dri/card* /dev/dri/renderD*; do
    if [[ -e "$device" ]]; then args+=(--group-add "$(stat -c %g "$device")"); fi
  done
fi
docker run "${args[@]}" "$image" bash scripts/handoff/run175.sh "${1:---check}"
