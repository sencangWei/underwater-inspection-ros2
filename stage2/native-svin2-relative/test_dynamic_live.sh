#!/usr/bin/env bash
set -euo pipefail
here=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
tmp=$(mktemp -d)
trap 'if [[ -f "$tmp/mailbox-test" ]]; then rm -- "$tmp/mailbox-test"; fi; rmdir -- "$tmp"' EXIT
"${CXX:-c++}" -std=c++17 -O2 -Wall -Wextra -Werror -pthread -I/usr/include/eigen3 \
    "$here/test_dynamic_live_seed.cpp" -o "$tmp/mailbox-test"
"$tmp/mailbox-test"
printf '%s\n' 'Live mailbox bounds, payload and source/receipt chronology passed.'
