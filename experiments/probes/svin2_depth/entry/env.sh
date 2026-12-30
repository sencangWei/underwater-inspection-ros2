# Source from the B0 WSL repository root. Requires the saved img1230
# build and the local 2026-12-30 Stonefish fixture, not an installed node.
export m="$(pwd -P)"
export w=/home/ubuntu/b0-7626b6a-sensors-20261228
export ip="$m/experiments/probes/svin2_depth/entry"
export it="$m/.local/tmp/entry-1230" n="$m/.local/tmp/night-1230"
export nt="$m/.local/tmp/nav-take-1229" gw="$m/.local/tmp/global-errors-1230"
export ar="$m/.local/tmp/shared-img-1230" ref="$n/checkedImage"
export ie=/mnt/e/B0/WaterEntry1230
export f="$w/evidence/phase3/B0_live_opti_echo_omniscan3d_manual_accept_"
[[ -f "$ip/entry.hpp" && -f "$ref/okvis_node" && -d /mnt/e/B0 ]] || return 1
mkdir -p "$it" "$ie"
