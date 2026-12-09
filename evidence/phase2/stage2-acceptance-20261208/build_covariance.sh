#!/usr/bin/env bash
set -eo pipefail
here=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
repo=$(realpath "$here/../../..")
main="$repo/.local/stage2-svin2-main"
cache="$main/build-vendored-apps-metis-link/okvis_ros"
overlay="$repo/.local/stage2-svin2-acceptance"
base="$main/src/SVIn/okvis_ros"
src="$overlay/src/okvis_ros"
mkdir -p "$src" "$overlay/build/include" "$overlay/build/lib/CMake"
rsync -a --exclude=.git "$base/" "$src/"
python3 "$here/prepare_covariance.py" "$base" "$src" "$here/svin2-ros2-state-marginals.patch"
patch --batch --forward -d "$src" -p1 < "$here/visual-rotation-only-preserve-translation.patch"
patch --batch --forward -d "$src" -p1 < "$here/stage2_depth_jacobian_abi.patch"
patch --batch --forward -d "$src" -p1 < "$here/stage2_bench_fixture.patch"
patch --batch --forward --fuzz=0 -d "$src" -p1 < "$here/stream-merge/native-relative-stream-acceptance.patch"
patch --batch --forward --fuzz=0 -d "$src" -p1 < "$here/stage2_weak_visual_consensus.patch"
patch --batch --forward --fuzz=0 -d "$src" -p1 < "$here/../stage2-t2-repair-20261209/factor-audit/stage2_retain_fixture_pose.patch"
patch --batch --forward --fuzz=0 -d "$src" -p1 < "$here/../stage2-t2-repair-20261209/factor-audit/stage2_visual_ransac_budget.patch"
install -m644 "$here/stage2_marginal_covariance.hpp" "$src/okvis/okvis_ceres/src/stage2_marginal_covariance.hpp"
install -m644 "$here/stage2_square_root_covariance.hpp" "$src/okvis/okvis_ceres/src/stage2_square_root_covariance.hpp"
install -m644 "$here/stage2_joint_sonar_range.hpp" "$src/okvis/okvis_ceres/src/stage2_joint_sonar_range.hpp"
# Reuse already compiled pinned dependencies; do not start network builds.
rsync -a "$cache/include/opengv" "$overlay/build/include/"
cp -a "$cache/lib/libopengv.a" "$overlay/build/lib/"
rsync -a "$cache/lib/CMake/opengv" "$overlay/build/lib/CMake/"
python3 - "$src/okvis/CMakeLists.txt" <<'PY'
from pathlib import Path
import sys
p=Path(sys.argv[1]); s=p.read_text()
a=s.index('ExternalProject_Add(opengv_external')
b=s.index('add_library(opengv STATIC IMPORTED)',a)
p.write_text(s[:a]+'add_custom_target(opengv_external)\n'+s[b:])
PY
source /opt/ros/humble/setup.bash
metis=/usr/lib/x86_64-linux-gnu/libmetis.so.5.1.0
cmake -S "$src" -B "$overlay/build" \
  "-DCMAKE_INSTALL_PREFIX=$overlay/install" -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF \
  -DBUILD_APPS=ON -DUSE_SYSTEM_CERES=ON "-DCeres_DIR=$cache/lib/cmake/Ceres" \
  "-DCMAKE_CXX_FLAGS=-I$cache/include" \
  -DUSE_SYSTEM_BRISK=ON "-Dbrisk_DIR=$main/deps/ethz-brisk-install/lib/cmake/brisk" \
  "-DMETIS_INCLUDE_DIR=$main/deps/metis/usr/include" "-DMETIS_LIBRARY=$metis" "-DMETIS_LIBRARY_RELEASE=$metis" \
  -DCXSPARSE_INCLUDE_DIR=/usr/include/suitesparse -DN_CORES=3
cmake --build "$overlay/build" --parallel 3 --target okvis_node
mkdir -p "$overlay/install/lib/okvis_ros"
install -m755 "$overlay/build/okvis_node" "$overlay/install/lib/okvis_ros/okvis_node"
sha256sum "$overlay/install/lib/okvis_ros/okvis_node"
