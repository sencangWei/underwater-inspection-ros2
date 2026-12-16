#!/usr/bin/env bash
# Near the inspection panel, keep the same requested pose and current.
# B1 and T4 differ by Jerlov only. This does not claim real-water visibility.
set -eo pipefail
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$root"
sequence="${STAGE1_OPTICS_SEQUENCE:-3}"
for case in B1 T4; do
    bash stage1/run_case.sh "$case" "$sequence" --spawn 2.85 0.0 2.50 --hold-pose --duration 12
    source scripts/env.sh
    source stage1/bridge/setup.sh
    printf -v dir 'evidence/phase1/%s_truth_%02d' "$case" "$sequence"
    python3 stage1/tools/audit_bag.py "$dir/raw" --out-dir "$dir/audit" \
      --sample-at near6=6 --sample-at near8=8 --sample-at near10=10 \
      --roi near6=160,120,320,240 --roi near8=160,120,320,240 --roi near10=160,120,320,240 \
      >> "$dir/run.log" 2>&1
done
