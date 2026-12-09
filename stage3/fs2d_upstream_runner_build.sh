#!/usr/bin/env bash
# Build only the offline adapter, against pinned upstream FS2D and local dev headers.
set -euo pipefail
root=$(realpath "$(dirname "$0")/..")
pin=b4d09497b4bc0ff5db1652f0261341c2a15662c8
src="$root/.local/fs2d-src"
build="$root/.local/fs2d-build"
deps="$root/.local/fs2d-deps/root/usr"
if [[ ! -d "$src/.git" ]]; then
    git init "$src"
    git -C "$src" remote add origin https://github.com/constructor-robotics/fourier-soft-2d.git
    git -C "$src" fetch --depth 1 origin "$pin"
    git -C "$src" checkout --detach FETCH_HEAD
fi
[[ $(git -C "$src" rev-parse HEAD) == "$pin" ]]
git -C "$src" diff --quiet HEAD --
mkdir -p "$build/project"
for dir in soft20 registration tools; do
    ln -sfn "$src/src/$dir" "$build/project/$dir"
done
# Adopt the complete unmodified upstream source list and compile/link flags.
sed "/fourier_soft2D_pcl/d; s|registrationOfTwoImageScans.cpp|$root/stage3/fs2d_upstream_runner.cpp|; s|add_executable(fourier_soft2D |add_executable(fs2d_upstream_cli |; s|target_link_libraries(fourier_soft2D |target_link_libraries(fs2d_upstream_cli |" \
    "$src/src/CMakeLists.txt" > "$build/project/CMakeLists.txt"
cmake -S "$build/project" -B "$build" -DCMAKE_BUILD_TYPE=Release \
    -DCMAKE_C_FLAGS="-I$deps/include" -DCMAKE_CXX_FLAGS="-I$deps/include" \
    -DCMAKE_EXE_LINKER_FLAGS="-L$deps/lib/$(gcc -dumpmachine)"
cmake --build "$build" --target fs2d_upstream_cli --parallel 2
sha256sum "$build/fs2d_upstream_cli"
