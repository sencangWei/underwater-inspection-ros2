#!/usr/bin/env bash
# From the calibrated WSL checkout, compile into a fresh directory and compare
# the numerical kernels with a read-only C17 archive. Never install in place.
set -euo pipefail
if [[ $# != 2 ]]; then
    echo "usage: $0 NEW_OUTPUT_DIR C17_DIRECTORY" >&2
    exit 2
fi
target=$(realpath -m "$1")
reference=$(realpath -e "$2")
cd "$(dirname "$0")/../../../.."
work=/home/awei/underwater-inspection-ros2
for f in okvis_node libokvis_ceres.a libokvis_ros_lib.a libokvis_multisensor_processing.a include/okvis/ceres/Map.hpp; do
    test -s "$reference/$f"
done
test -d .local/okvis-optimized/build
test -d .local/okvis-echo-omni
mkdir -- "$target"
touch "$target/.c-experiment"
docker run --rm --network none --user "$(id -u):$(id -g)" \
    -e HOME=/tmp -e PYTHONDONTWRITEBYTECODE=1 \
    -e OPENBLAS_NUM_THREADS=1 -e OMP_NUM_THREADS=1 \
    -v "$PWD:$work:ro" -w "$work" -v "$reference:/reference:ro" \
    -v "$target:$work/.local/okvis-echo-omni" rov-b0:175 bash -ec '
    source /opt/ros/humble/setup.bash
    source install/setup.bash
    export STAGE1_BRIDGE_BUILD_ROOT="$PWD/.local/stage2-sample-clock-fls"
    source stage1/bridge/setup.sh
    P="$PWD/.local/stage3-humble/root"
    export PYTHONPATH="$P/opt/ros/humble/lib/python3.10/site-packages:$P/opt/ros/humble/local/lib/python3.10/dist-packages:$PYTHONPATH"
    export LD_LIBRARY_PATH="$P/opt/ros/humble/lib:$P/opt/ros/humble/lib/x86_64-linux-gnu:$P/usr/lib/x86_64-linux-gnu:$PWD/.local/stage2-svin2-acceptance/build:$STAGE1_BRIDGE_BUILD_ROOT/core-install/lib:$LD_LIBRARY_PATH"
    ulimit -c 0
    python3 experiments/probes/svin2_depth/build_candidate.py --manual
    python3 experiments/probes/svin2_depth/manual/check.py'
sha256sum "$target/okvis_node"
