#!/usr/bin/env bash
set -euo pipefail
here=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
root=$(realpath "$here/../..")
base="$root/.local/stage2-svin2-main"
source_okvis="$base/src/SVIn/okvis_ros/okvis"
build="$base/build-vendored-apps-metis-link/okvis_ros"
tmp=$(mktemp -d)
trap 'rm -rf -- "$tmp"' EXIT
"${CXX:-c++}" -std=c++20 -O1 -Wall -Wextra -march=native -mssse3 \
    -I"$build/include" -isystem /usr/include/eigen3 \
    -I"$source_okvis/okvis_kinematics/include" -I"$source_okvis/okvis_ceres/include" \
    -I"$source_okvis/okvis_util/include" -I"$source_okvis/okvis_time/include" \
    -I"$source_okvis/okvis_common/include" -I"$source_okvis/okvis_cv/include" \
    -isystem /usr/include/opencv4 "$here/test_relative_horizontal.cpp" \
    "$build/okvis/okvis_ceres/libokvis_ceres.a" "$build/okvis/okvis_kinematics/libokvis_kinematics.a" \
    "$build/okvis/okvis_time/libokvis_time.a" \
    "$build/lib/libceres.a" \
    -lspqr -lcholmod -lccolamd -lcamd -lcolamd -lamd -lsuitesparseconfig -lcxsparse \
    -l:libmetis.so.5 -lopenblas -ltbb -ltbbmalloc -lglog -lgflags -lpthread -lm -ldl \
    -o "$tmp/test-relative-horizontal"
"$tmp/test-relative-horizontal"
