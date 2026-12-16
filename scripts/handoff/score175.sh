#!/usr/bin/env bash
# Use a closed Stonefish bag. Never open the recorder's live SQLite file.
set -eo pipefail
cd "$(dirname "$0")/../.."
if [[ ${1:-} == reference ]]; then
  cache=$PWD/.local/handoff175
  grep '  record.zip$' scripts/handoff/SHA256SUMS | (cd "$cache" && sha256sum -c - >&2)
  run=$(mktemp -d "$cache/score.XXXXXXXX")
  trap 'rm -r -- "$run"' EXIT
  unzip -q "$cache/record.zip" -d "$run"
else
  seq=${1:?Pass reference or the number of a completed run}
  [[ "$seq" =~ ^[1-9][0-9]{0,5}$ ]] || exit 2
  printf -v run '%s/evidence/local-b0/B0_svin2_rear_pillar_survey_%02d' "$PWD" "$seq"
fi
if [[ ! -f "$run/summary.json" || ! -f "$run/raw/metadata.yaml" ]]; then
  echo 'No closed successful run. Check the number and any _failed/summary.json.' >&2
  exit 1
fi
source scripts/env.sh
export PYTHONPATH="$PWD/stage3:$PWD/stage4:${PYTHONPATH:-}"
python3 stage3/native_fls/score_detour.py "$run"
