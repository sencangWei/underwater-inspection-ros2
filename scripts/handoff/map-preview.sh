#!/bin/bash
set -euo pipefail
cd "$(dirname "$0")/../.."
run="evidence/local-b0/B0_svin2_rear_pillar_survey_${1:-182}"
[[ ${1:-182} =~ ^[0-9]+$ ]] && [[ -f "$run/detour.npz" ]] || { echo "Missing survey archive"; exit 1; }
for attempt in {1..30}; do
    if docker info >/dev/null 2>&1; then break; fi
    sleep 1
done
exec docker run --rm --name b0-goal-preview --network host --user "$(id -u):$(id -g)" \
    -v "$PWD/stage3:/work/stage3:ro" -v "$PWD/$run:/archive/$run:ro" -w /work \
    -e HOME=/tmp rov-b0:175 bash -c 'source /opt/ros/humble/setup.bash; exec python3 stage3/goal_preview.py "$1"' _ "/archive/$run"
