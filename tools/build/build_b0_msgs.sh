#!/usr/bin/env bash
# Build the b0_msgs ROS 2 interface package into the workspace install prefix.
set -euo pipefail
cd "$(dirname "$0")/../.."
source /opt/ros/humble/setup.bash
colcon build --packages-select b0_msgs --merge-install --install-base install --base-paths src
