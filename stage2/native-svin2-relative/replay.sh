#!/usr/bin/env bash
# Isolated, sensor-only replay. Neither this script nor the player starts any controller.
set -euo pipefail
here=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
root=$(realpath "$here/../..")
if [[ $# != 6 || ! "$4" =~ ^[1-9][0-9]{0,2}$ || "$4" == 73 || "$4" -gt 232 ||
      ( "$5" != on && "$5" != off ) ]]; then
    printf 'Usage: %s RAW_BAG CONFIG NEW_OUT LOCAL_DOMAIN on|off MANIFEST\n' "$0" >&2
    exit 2
fi
set +u
source /opt/ros/humble/setup.bash
source "$root/.local/stage2-svin2-main/install-vendored-apps-metis-link/local_setup.bash"
set -u
lane="$root/.local/stage2-svin2-relative/install"
export AMENT_PREFIX_PATH="$lane:${AMENT_PREFIX_PATH:-}"
export LD_LIBRARY_PATH="$lane/lib:${LD_LIBRARY_PATH:-}"
export ROS_DOMAIN_ID="$4" ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export FASTRTPS_DEFAULT_PROFILES_FILE="$root/stage1/config/fastdds.xml"
export STAGE2_VIO_STARTUP_MODE=supported_stationary STAGE2_VIO_STATE_TRACE=1
export STAGE2_RELATIVE_XY_MODE="$5" STAGE2_RELATIVE_XY_MANIFEST
STAGE2_RELATIVE_XY_MANIFEST=$(realpath -e "$6")
[[ $(ros2 pkg prefix okvis_ros) == "$lane" ]]
test -r "$1/raw_0.db3"
test -x "$lane/lib/okvis_ros/okvis_node"
python3 "$root/stage2/run_b0_vio_smoke.py" "$1" "$2" "$3" \
    --sim-depth-density 1031 --sim-depth-gravity 9.81 --sim-sonar
