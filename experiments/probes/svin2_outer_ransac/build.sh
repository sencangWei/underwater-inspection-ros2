#!/usr/bin/env bash
# Run from the B0 root. Layer the outer sampling patch on the stereo and GP3P fixes.
set -euo pipefail
work=/home/awei/underwater-inspection-ros2
src=experiments/probes/svin2_outer_ransac
stereo=experiments/probes/svin2_stereo_ransac
base=.local/tmp/entry-1230/dyn
input=.local/stage2-svin2-acceptance/src/okvis_ros/okvis/okvis_frontend/src/Frontend.cpp
out=$(mktemp -d "$PWD/.local/tmp/outer-candidate-XXXXXXXX")
echo "Outer candidate directory: $out"
patch --forward --batch --fuzz=0 -o "$out/stereo.cpp" "$input" < "$stereo/frontend.patch"
patch --forward --batch --fuzz=0 -o "$out/input.cpp" "$out/stereo.cpp" < "$src/frontend.patch"
cp "$base"/{libokvis_ros_lib.a,libokvis_multisensor_processing.a,libokvis_ceres.a,okvis_node.cpp.o} "$out/"
opts=(--rm --network none --user "$(id -u):$(id -g)" -e HOME=/tmp -e PYTHONDONTWRITEBYTECODE=1
      -e OPENBLAS_NUM_THREADS=1 -v "$PWD:$work:ro" -v "$out:/out" -w "$work")
docker run "${opts[@]}" -v "$out/input.cpp:$work/$input:ro" rov-b0:175 bash -ec '
    source /opt/ros/humble/setup.bash
    source install/setup.bash
    python3 experiments/probes/svin2_gp3p/build_candidate.py
    python3 "$2/check_stereo.py"
    python3 "$1/check_outer.py"
' bash "$src" "$stereo"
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
