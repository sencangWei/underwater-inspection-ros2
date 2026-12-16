#!/usr/bin/env bash
# Run the requested conditions serially. Do not silently retry or overwrite failed outputs.
set -eo pipefail
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$root"
seq="${STAGE1_MATRIX_SEQUENCE:-1}"
duration="${STAGE1_MATRIX_DURATION:-27}"
if (( $# == 0 )); then
  set -- B0 B1 T1 T2 T4 S1 D1 T5
fi
for condition in "$@"; do
  bash stage1/run_case.sh "$condition" "$seq" --duration "$duration"
  source scripts/env.sh
  source stage1/bridge/setup.sh
  printf -v name '%s_truth_%02d' "$condition" "$seq"
  run="evidence/phase1/$name"
  python3 stage1/tools/audit_bag.py "$run/raw" --out-dir "$run/audit" \
    --sample-at early=5 --sample-at straight=11 --sample-at turn=21 \
    --expected-hz left=10 --expected-hz right=10 --expected-hz imu=50 \
    --expected-hz pressure=10 --expected-hz msis=20 >> "$run/run.log" 2>&1
  if [[ "${STONEFISH16_STOCK:-0}" != 1 ]]; then
    python3 stage1/tools/audit_current.py "$run" >> "$run/run.log" 2>&1
  fi
done
