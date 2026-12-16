#!/usr/bin/env bash
# Reuse the GPLv3 upstream checkouts and the same patches as scripts/build.sh.
# Never reset a checkout or write to the user's Git index.
set -euo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../../.."
case "${1:-}" in
  '') check_only=false ;;
  --check) check_only=true ;;
  *) echo "Usage: $0 [--check]" >&2; exit 2 ;;
esac

tmp=$(mktemp -d)
trap 'if [[ -f "$tmp/expected" ]]; then unlink "$tmp/expected"; fi; rmdir "$tmp"' EXIT
prepare() {
  local repo=$1 license=$2 expected patch
  shift 2
  expected=$(git rev-parse "HEAD:$repo")
  if [[ ! -e "$repo/.git" ]] && ! "$check_only"; then
    git submodule update --init --depth 1 -- "$repo"
  fi
  if [[ ! -e "$repo/.git" || ! -s "$repo/$license" ]] ||
     [[ $(git -C "$repo" rev-parse HEAD) != "$expected" ]]; then
    echo "$repo: expected checkout $expected with $license" >&2
    exit 1
  fi

  # Check all patch prerequisites before modifying this checkout.
  (
    export GIT_INDEX_FILE="$tmp/expected"
    git -C "$repo" read-tree HEAD
    for patch in "$@"; do
      git -C "$repo" apply --cached "$PWD/patches/$patch"
    done
  )
  if ! "$check_only"; then
    for patch in "$@"; do
      if git -C "$repo" apply --check "$PWD/patches/$patch" 2>/dev/null; then
        git -C "$repo" apply "$PWD/patches/$patch"
      else
        git -C "$repo" apply --reverse --check "$PWD/patches/$patch"
      fi
    done
  fi
  if ! GIT_INDEX_FILE="$tmp/expected" git -C "$repo" diff --quiet --; then
    echo "$repo: tracked files differ from the patched upstream revision" >&2
    GIT_INDEX_FILE="$tmp/expected" git -C "$repo" diff --stat --
    exit 1
  fi
  echo "$repo OK ($expected + repository patches)"
}
prepare third_party/stonefish_sim LICENSE stonefish_runtime.patch stonefish_thruster_thread.patch
prepare third_party/stonefish COPYING.txt stonefish_render_isolation.patch
