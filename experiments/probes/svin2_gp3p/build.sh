#!/usr/bin/env bash
# Run from the WSL repository root. Only the new output directory is writable.
set -euo pipefail
work=/home/awei/underwater-inspection-ros2
src=experiments/probes/svin2_gp3p
base=.local/tmp/entry-1230/dyn
out=$(mktemp -d "$PWD/.local/tmp/gp3p-candidate-XXXXXXXX")
echo "GP3P candidate directory: $out"
cp "$base"/{libokvis_ros_lib.a,libokvis_multisensor_processing.a,libokvis_ceres.a,okvis_node.cpp.o} "$out/"
opts=(--rm --network none --user "$(id -u):$(id -g)" -e HOME=/tmp -e PYTHONDONTWRITEBYTECODE=1
      -e OPENBLAS_NUM_THREADS=1 -v "$PWD:$work:ro" -v "$out:/out" -w "$work")
docker run "${opts[@]}" rov-b0:175 bash -ec '
    source /opt/ros/humble/setup.bash
    source install/setup.bash
    g++ -O3 -march=native -std=c++20 -DNDEBUG -I.local/stage2-svin2-acceptance/build/include \
        -I/usr/include/eigen3 "$1/test_gp3p.cpp" .local/okvis-optimized/build/lib/libopengv.a \
        -o /out/test_gp3p
    /out/test_gp3p
    python3 "$1/build_candidate.py"
' bash "$src"
lib=.local/okvis-optimized/build/okvis/okvis_frontend/libokvis_frontend.a
docker run "${opts[@]}" -v "$out/libokvis_frontend.a:$work/$lib:ro" rov-b0:175 bash -ec '
    source /opt/ros/humble/setup.bash
    source install/setup.bash
    python3 -c "from pathlib import Path; import sys
sys.path.insert(0, \"stage3/native_sonar\")
import build
build.link_program(Path(\"/out\"), Path.cwd()/\".local/okvis-optimized/build\")"
'
sha256sum "$out/okvis_node"
