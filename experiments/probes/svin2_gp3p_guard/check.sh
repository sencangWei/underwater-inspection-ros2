#!/usr/bin/env bash
# Run from the B0 root, passing the isolated build directory.
set -euo pipefail
src=experiments/probes
scratch=$(mktemp -d "$PWD/.local/tmp/guard-check-XXXXXXXX")
echo "Check directory: $scratch"
cp "$1"/{Frontend.cpp,stable_gp3p.hpp} "$src"/svin2_gp3p/test_gp3p.cpp "$src"/svin2_gp3p_guard/test_model.cpp "$scratch/"
docker run --rm --network none --user "$(id -u):$(id -g)" -e HOME=/tmp -e PYTHONDONTWRITEBYTECODE=1 \
  -v "$PWD:/work:ro" -v "$scratch:/out" -w /work rov-b0:175 bash -ec '
    for name in test_model test_gp3p; do
      g++ -O3 -march=native -std=c++20 -DNDEBUG -I.local/stage2-svin2-acceptance/build/include \
        -I/usr/include/eigen3 "/out/$name.cpp" .local/okvis-optimized/build/lib/libopengv.a -o "/out/$name"
      "/out/$name"
      echo "$name passed"
    done
    python3 experiments/probes/svin2_gp3p_guard/check_review.py
    python3 experiments/probes/svin2_stereo_ransac/check_stereo.py
    python3 experiments/probes/svin2_outer_ransac/check_outer.py
  '
