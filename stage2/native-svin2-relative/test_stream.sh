#!/usr/bin/env bash
set -euo pipefail
here=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
tmp=$(mktemp -d)
trap 'if [[ -f "$tmp/test-stream" ]]; then rm -- "$tmp/test-stream"; fi; rmdir -- "$tmp"' EXIT
"${CXX:-c++}" -std=c++20 -O2 -Wall -Wextra -Werror -pthread \
    "$here/test_relative_stream.cpp" -o "$tmp/test-stream"
"$tmp/test-stream" "$here/../../evidence/phase2/t2-native-relative-20261208/dark-relative-xy.tsv"
