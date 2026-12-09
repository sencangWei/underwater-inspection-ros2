#!/usr/bin/env bash
# Prepare the tested Stage 2 base source in a separate clean checkout.
set -euo pipefail
root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
checkout=$(realpath -- "${1:?Provide a clean SVIn checkout at the pinned revision}")
test "$(git -C "$checkout" rev-parse HEAD)" = ad23a533a438c997d5267ccb6c338198b8af95b9
test -z "$(git -C "$checkout" status --porcelain --untracked-files=normal)" || {
    printf '%s\n' 'Use a fresh clean pinned checkout; existing edits were not changed.' >&2
    exit 1
}
patches=(
    evidence/phase2/svin2-main-humble-preflight-20261208/brisk-cmake-compat.patch
    stage2/patches/svin2-ros2-gauge-depth.patch
    stage2/patches/svin2-ros2-msis-experimental.patch
    stage2/patches/svin2-ros2-ransac-keypoint-index.patch
    stage2/patches/svin2-ros2-supported-stationary-startup.patch
    evidence/phase2/vio-bootstrap-fix-20261208/guarded-state-trace.patch
)
for patch in "${patches[@]}"; do
    git -C "$checkout" apply --check "$root/$patch"
    git -C "$checkout" apply "$root/$patch"
done
install -m644 "$root/stage2/vendor_overlay/StationaryStartup.hpp" \
    "$checkout/okvis_ros/okvis/okvis_multisensor_processing/include/okvis/StationaryStartup.hpp"
