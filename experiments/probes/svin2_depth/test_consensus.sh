#!/usr/bin/env bash
# From the B0 repository root. Apply the experiment only in a disposable container.
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
root=$PWD/.local/stage2-svin2-acceptance
src=$root/src/okvis_ros/okvis/okvis_frontend/src/Frontend.cpp
docker run --rm -i --network none --user "$(id -u):$(id -g)" \
  -v "$here:/test:ro" -v "$root/build:/deps:ro" -v "$src:/src.cpp:ro" \
  -w /tmp rov-b0:175 bash -eu <<'END'
cp /src.cpp Frontend.cpp
patch --batch --fuzz=0 Frontend.cpp /test/Frontend.cpp.patch
sed -n '/^\/\/ OpenGV binds/,/^}/p' Frontend.cpp > seed.inc
sed -n '/^  \/\/ A weak 3D fit/,/^  if (traceSupport)/{ /if (traceSupport)/!p; }' Frontend.cpp > gate.inc
test "$(grep -c 'seedFrame(' Frontend.cpp)" = 6
sha256sum Frontend.cpp seed.inc /deps/lib/libopengv.a
g++ -std=c++20 -O0 -march=native -I. -I/deps/include -I/usr/include/eigen3 \
  /test/test_consensus.cpp /deps/lib/libopengv.a -o check
./check
END
