#!/usr/bin/env bash
set -eo pipefail
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$root"
source scripts/env.sh
if [[ -f stage1/bridge/setup.sh && ${STONEFISH16_STOCK:-0} != 1 ]]; then
  source stage1/bridge/setup.sh
else
  source "$HOME/ros2_ws/install/local_setup.bash"
  export AMENT_PREFIX_PATH="$HOME/ros2_ws/install/stonefish_ros2:${AMENT_PREFIX_PATH:-}"
  export LD_LIBRARY_PATH="$HOME/ros2_ws/install/stonefish_ros2/lib:/usr/local/lib:${LD_LIBRARY_PATH:-}"
fi
export ROS_DOMAIN_ID="${STAGE1_ROS_DOMAIN_ID:-84}"
export ROS_LOCALHOST_ONLY=1
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export FASTRTPS_DEFAULT_PROFILES_FILE="$root/stage1/config/fastdds.xml"
exec python3 stage1/tools/run_case.py "$@"
