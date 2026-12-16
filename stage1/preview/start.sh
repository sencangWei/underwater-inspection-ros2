#!/usr/bin/env bash
# Start the presentation scene only. No controller, bag, or acceptance output.
set -eo pipefail
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
unit=rov-seafloor-demo.service

if [[ "${1:-}" == --run ]]; then
    cd "$root"
    source scripts/env.sh
    source stage1/bridge/setup.sh
    export ROS_DOMAIN_ID=117 ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
    export FASTRTPS_DEFAULT_PROFILES_FILE="$root/stage1/config/fastdds.xml"
    export STONEFISH_UI_ZH=1 STONEFISH_PREVIEW_OVERVIEW=1 STONEFISH_PREVIEW_CENTER_DEPTH=8.5
    work="$(mktemp -d "${XDG_RUNTIME_DIR:-/tmp}/rov-seafloor-demo.XXXXXXXX")"
    export ROS_LOG_DIR="$work/log"
    python3 stage1/preview/render_scene.py "$work/scene" \
        --bathymetry "$root/stage1/preview/data/coconut_island_025m.npz" \
        --artificial-relief --peripheral-habitat
    python3 stage1/preview/lighting.py "$work/scene" --panel-light --hold-for-display
    prefix="$STAGE1_BRIDGE_BUILD_ROOT/bridge-install"
    export LD_LIBRARY_PATH="$prefix/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
    exec "$prefix/lib/stonefish_ros2/stonefish_simulator" \
        "$root/install/share/stonefish_description" "$work/scene/world.scn" 100.0 1184 740 medium \
        --ros-args -r __ns:=/stage1_preview
fi

if systemctl --user is-active --quiet "$unit"; then
    exit 0
fi
desktop_env=()
for desktop_var in DISPLAY XAUTHORITY XDG_RUNTIME_DIR; do
    if [[ -n "${!desktop_var:-}" ]]; then
        desktop_env+=("--setenv=$desktop_var=${!desktop_var}")
    fi
done
if ! systemd-run --user --quiet --collect --unit="$unit" \
    --description='Stonefish 海底地形展示' --working-directory="$root" \
    "${desktop_env[@]}" "$root/stage1/preview/start.sh" --run; then
    if command -v zenity >/dev/null; then
        zenity --error --title='海底地形展示' --text='无法启动。请在终端运行 stage1/preview/start.sh 查看错误。'
    fi
    exit 1
fi
