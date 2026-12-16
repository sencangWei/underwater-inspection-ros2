#!/bin/bash
set -eo pipefail
root=${1:?fresh scratch directory}
seq=${2:?trial number}
extra=()
route=pier
case "${3:-capture}" in
  capture) mode=(--pillar-sensor-bag "$root/paired$seq") ;;
  prescan) mode=(--b0-live-orbit); route=detour; extra=(--detour-prescan) ;;
  detour) mode=(--b0-live-orbit); route=detour ;;
  approach) mode=(--b0-live-orbit); route=approach ;;
  live) mode=(--b0-live-orbit) ;;
  *) echo "Expected capture, live, approach, detour or prescan" >&2; exit 2 ;;
esac
if [[ ${3:-capture} == prescan && -n ${4:-} ]]; then
  extra+=(--pipe-display-hz "$4")
fi
source scripts/env.sh
export STAGE1_BRIDGE_BUILD_ROOT="$PWD/.local/stage2-sample-clock-fls"
source stage1/bridge/setup.sh
export STAGE2_VIO_STATE_TRACE=1 STAGE2_VISUAL_ASSOCIATION_TRACE=1 STAGE2_VIO_SOLVER_TRACE=1 OPENBLAS_NUM_THREADS=1
cfg=$(echo evidence/phase3/b0-native-velocity-fix*/*04_failed/config_snapshot)
python3 stage3/run_b0_multiview_survey.py --domain 211 --sequence "$seq" --evidence-root "$root" \
 "${mode[@]}" --rear-pillar --pillar-rings --pillar-corners \
 --pillar-fls --pillar-fls-hz 20 --pillar-estimator vio-pressure --pillar-full-budget \
 --pipe-dispatch-on-pair --pipe-stereo-poll-build .local/dual-fls41-poll/build_provenance.json \
 --pipe-full-qr-build "$cfg/native-build.json" --pipe-stereo-first-build .local/dual-fls41-core/build_provenance.json \
 --pipe-optical-spectrum --pillar-half-rate --pillar-retry-direct --site-survey --sonar-sweep \
 --guarded-sweep "$route" "${extra[@]}" --b0-highlight-limit --b0-clahe --b0-imu-hz 200 --b0-physics-hz 200
