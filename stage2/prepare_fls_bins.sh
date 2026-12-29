#!/usr/bin/env bash
# Build a read-only mount source from the installed Stonefish shader.
set -euo pipefail
cd "$(dirname "$0")/.."
source_file=.local/stage2-sample-clock-fls/core-install/share/Stonefish/shaders/flsOutput.comp
target=.local/fls-bins/flsOutput.comp
echo "54d27aa3f9f4746e0fec01969c0eb381be63a9087f99422c39fc4c4969faa804  $source_file" | sha256sum -c --quiet -
mkdir -p "$(dirname "$target")"
tmp=$(mktemp "$target.XXXXXX")
trap 'rm -f -- "$tmp"' EXIT
patch --batch --fuzz=0 --silent -o "$tmp" "$source_file" <stage2/patches/stonefish-1.6-fls-bins.patch
echo "7418a92b31360d390445b7d04a642af88efbb63a224955023d577960cc555500  $tmp" | sha256sum -c --quiet -
chmod 444 "$tmp"
mv -fT "$tmp" "$target"
realpath "$target"
