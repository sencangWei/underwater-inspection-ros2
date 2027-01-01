#!/usr/bin/env bash
# Run in the B0 root with the existing svin2_match_ties candidate directory.
set -euo pipefail
base=$1
src=experiments/probes/svin2_gp3p_guard
work=/home/awei/underwater-inspection-ros2
input=.local/stage2-svin2-acceptance/src/okvis_ros/okvis/okvis_frontend/include/okvis/Frontend.hpp
out=$(mktemp -d "$PWD/.local/tmp/guard-candidate-XXXXXXXX")
echo "Guard candidate directory: $out"
cp "$base"/{libokvis_ros_lib.a,libokvis_multisensor_processing.a,libokvis_ceres.a,okvis_node.cpp.o,libokvis_frontend.a,libokvis_matcher.a,Frontend.cpp,stable_gp3p.hpp} "$out/"
cp "$input" "$out/Frontend.hpp"
patch --batch --forward --fuzz=0 -d "$out" -p1 < "$src/guard.patch"
patch --batch --forward --fuzz=0 -d "$out" -p1 < "$src/short.patch"
run_candidate() {
    docker run --rm --network none --user "$(id -u):$(id -g)" -e HOME=/tmp -e PYTHONDONTWRITEBYTECODE=1 \
        -e OPENBLAS_NUM_THREADS=1 -v "$PWD:$work:ro" -v "$out:/out" -w "$work" "$@"
}
run_candidate -v "$out/Frontend.hpp:$work/$input:ro" rov-b0:175 python3 "$src/compile_frontend.py"
libs=$work/.local/okvis-optimized/build/okvis
run_candidate -v "$out/libokvis_frontend.a:$libs/okvis_frontend/libokvis_frontend.a:ro" \
    -v "$out/libokvis_matcher.a:$libs/okvis_matcher/libokvis_matcher.a:ro" rov-b0:175 bash -ec '
    source /opt/ros/humble/setup.bash
    source install/setup.bash
    python3 -c "from pathlib import Path; import sys
sys.path.insert(0, \"stage3/native_sonar\")
import build
build.link_program(Path(\"/out\"), Path.cwd()/\".local/okvis-optimized/build\")"
'
sha256sum "$out/okvis_node"
