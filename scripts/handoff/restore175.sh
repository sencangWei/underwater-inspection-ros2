#!/usr/bin/env bash
# Restore into a fresh checkout. No system installs, no overwriting local builds.
set -euo pipefail
cd "$(dirname "$0")/../.."
cache=$PWD/.local/handoff175
mkdir -p "$cache"
mode=${1:-runtime}
case "$mode" in
  runtime|dev|records|all|image) ;;
  *) echo 'Usage: restore175.sh [runtime|dev|records|all|image]' >&2; exit 2 ;;
esac
fetch() {
  local name=$1 blob="$cache/$1" hash
  hash=$(awk -v file="$name" '$2==file {print $1}' scripts/handoff/SHA256SUMS)
  [[ "$hash" =~ ^[0-9a-f]{64}$ ]]
  if [[ ! -f "$blob" ]]; then
    if [[ -n "${B0_ASSETS:-}" ]]; then
      cp "$B0_ASSETS/$name" "$blob"
    else
      gh release download b0-175 -R sencangWei/underwater-inspection-runtime -p "$name" -D "$cache"
    fi
  fi
  printf '%s  %s\n' "$hash" "$blob" | sha256sum -c -
}
restore() {
  local name=b0-175-$1.tar.zst
  fetch "$name"
  # Both kits contain identical ROS type-support libraries. Check existing
  # paths byte for byte before allowing a second extraction.
  local work
  work=$(mktemp -d "$cache/unpack.XXXXXXXX")
  tar --zstd --no-same-owner -xf "$cache/$name" -C "$work"
  /usr/bin/python3 - "$work" <<'PY'
import os, sys
from pathlib import Path
root = Path(sys.argv[1])
for f in root.rglob('*'):
    dest = f.relative_to(root)
    if dest.is_symlink():
        raise SystemExit(f'Refusing to overwrite link: {dest}')
    if dest.exists() and not (f.is_dir() and dest.is_dir()):
        if not (f.is_file() and dest.is_file() and f.read_bytes() == dest.read_bytes()):
            raise SystemExit(f'Conflicting path: {dest}. Use a fresh checkout.')
PY
  cp -an "$work"/. .
  rm -r -- "$work"
}
if [[ "$mode" == image ]]; then
  fetch rov-b0-175.docker.tar.zst
  zstd -dc "$cache/rov-b0-175.docker.tar.zst" | docker load
  exit
fi
if [[ "$mode" != records ]]; then restore runtime; fi
if [[ "$mode" == dev || "$mode" == all ]]; then restore dev; fi
if [[ "$mode" == records || "$mode" == all ]]; then
  fetch record.zip
  fetch velocity-results.zip
fi
