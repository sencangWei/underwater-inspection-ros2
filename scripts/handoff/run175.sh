#!/usr/bin/env bash
# Run only the B0 prescan profile. The original native manifests are path-bound.
set -eo pipefail
cd "$(dirname "$0")/../.."
canonical=/home/awei/underwater-inspection-ros2
if [[ "$PWD" != "$canonical" ]]; then
  command -v bwrap >/dev/null || { echo "Install bubblewrap for path mapping" >&2; exit 1; }
  mounts=()
  if [[ ! -d /home/awei ]]; then
    mounts=(--tmpfs /home --dir /home/awei)
    if [[ "$HOME" == /home/* ]]; then mounts+=(--bind "$HOME" "$HOME"); fi
  fi
  exec bwrap --bind / / --dev-bind /dev /dev --proc /proc "${mounts[@]}" \
    --bind "$PWD" "$canonical" --chdir "$canonical" bash scripts/handoff/run175.sh "$@"
fi
seq=${1:-176}
[[ "$seq" == --check || "$seq" =~ ^[1-9][0-9]{0,5}$ ]] || { echo 'Expected positive run number' >&2; exit 2; }
root=$PWD/evidence/local-b0
mkdir -p "$root"
cpu=()
if /usr/bin/python3 -c 'import os; exit(not set(range(20)) <= os.sched_getaffinity(0))'; then
  cpu=(--pipe-native-cpus '2,3,4,5,6,7' --pipe-aux-cpus '0,1,8,9,10,11,12,13,14,15,16,17,18,19')
fi
source scripts/env.sh
export STAGE1_BRIDGE_BUILD_ROOT="$PWD/.local/stage2-sample-clock-fls"
source stage1/bridge/setup.sh
export STAGE2_VIO_STATE_TRACE=1 STAGE2_VISUAL_ASSOCIATION_TRACE=1 STAGE2_VIO_SOLVER_TRACE=1 OPENBLAS_NUM_THREADS=1
cfg=evidence/phase3/b0-native-velocity-fix-20261212/B0_svin2_cross_pipe_survey_04_failed/config_snapshot
if [[ "$seq" == --check ]]; then
  python3 -c 'import cv2, numpy, scipy, yaml, rclpy, rosbag2_py, stonefish_control, transforms3d'
  for binary in .local/b0-fls-front/okvis_node .local/dual-fls41-poll/stonefish_simulator .local/dual-fls41-core/libStonefish.so .local/corners42/libstonefish_ros2_interface.so; do
    deps=$(ldd "$binary")
    if grep -F 'not found' <<<"$deps"; then exit 1; fi
  done
  python3 stage3/run_b0_multiview_survey.py --help >/dev/null
  glxinfo -B
  exit 0
fi
trial=()
if [[ ${B0_DETOUR_OFFSET:-0} == 1 ]]; then trial+=(--detour-offset); fi
exec python3 stage3/run_b0_multiview_survey.py "${trial[@]}" "${cpu[@]}" --pipe-display-hz 5 --b0-accel-prior --domain 211 --sequence "$seq" --evidence-root "$root" \
 --b0-live-orbit --rear-pillar --pillar-rings --pillar-corners \
 --pillar-fls --pillar-fls-hz 20 --pillar-estimator vio-pressure --pillar-full-budget \
 --pipe-dispatch-on-pair --pipe-stereo-poll-build .local/dual-fls41-poll/build_provenance.json \
 --pipe-full-qr-build "$cfg/native-build.json" --pipe-stereo-first-build .local/dual-fls41-core/build_provenance.json \
 --pipe-optical-spectrum --pillar-half-rate --pillar-retry-direct --site-survey --sonar-sweep \
 --guarded-sweep detour --detour-prescan --b0-highlight-limit --b0-clahe --b0-imu-hz 200 --b0-physics-hz 200
