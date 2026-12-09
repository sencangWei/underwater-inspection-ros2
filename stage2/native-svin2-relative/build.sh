#!/usr/bin/env bash
# Build a separate copy of the guarded Humble estimator against known built dependencies.
set -eo pipefail
here=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
root=$(realpath "$here/../..")
work="$root/.local/stage2-svin2-main"
stream=()
protocol=tsv
dynamic=false
live=false
acoustic=false
tilt_retention=false
if [[ "${1:-}" == --acoustic-tilt-retention ]]; then
    lane="$root/.local/stage2-svin2-acoustic-tilt-retention"
    stream=(--stream --dynamic-replay --dynamic-live --acoustic-native --acoustic-tilt-retention)
    protocol=ros_stream_and_tsv
    dynamic=true
    live=true
    acoustic=true
    tilt_retention=true
elif [[ "${1:-}" == --acoustic-native ]]; then
    lane="$root/.local/stage2-svin2-acoustic-native"
    stream=(--stream --dynamic-replay --dynamic-live --acoustic-native)
    protocol=ros_stream_and_tsv
    dynamic=true
    live=true
    acoustic=true
elif [[ "${1:-}" == --dynamic-live ]]; then
    lane="$root/.local/stage2-svin2-dynamic-live"
    stream=(--stream --dynamic-replay --dynamic-live)
    protocol=ros_stream_and_tsv
    dynamic=true
    live=true
elif [[ "${1:-}" == --dynamic-replay ]]; then
    lane="$root/.local/stage2-svin2-dynamic-replay"
    stream=(--stream --dynamic-replay)
    protocol=ros_stream_and_tsv
    dynamic=true
elif [[ "${1:-}" == --stream ]]; then
    lane="$root/.local/stage2-svin2-stream"
    stream=(--stream)
    protocol=ros_stream_and_tsv
else
    lane="${1:-$root/.local/stage2-svin2-relative}"
fi
deps="$work/build-vendored-apps-metis-link/okvis_ros"
metis=/usr/lib/x86_64-linux-gnu/libmetis.so.5.1.0
[[ $(git -C "$work/src/SVIn" rev-parse HEAD) == ad23a533a438c997d5267ccb6c338198b8af95b9 ]]
test -r "$deps/lib/libceres.a"
test -r "$deps/lib/libopengv.a"
test -r "$work/deps/ethz-brisk-install/lib/cmake/brisk/briskConfig.cmake"
if [[ ! -e "$lane" ]]; then
    python3 "$here/prepare_relative_build.py" "$work/src/SVIn" "$lane" "$deps" "${stream[@]}"
else
    python3 - "$lane/source-provenance.json" "$protocol" "$dynamic" "$live" "$acoustic" "$tilt_retention" <<'PY'
import json
import sys
with open(sys.argv[1]) as f:
    proven = json.load(f)
if (proven.get('relative_input_protocol', 'tsv') != sys.argv[2] or
        proven.get('dynamic_replay', False) != (sys.argv[3] == 'true') or
        proven.get('dynamic_live', False) != (sys.argv[4] == 'true') or
        proven.get('acoustic_native', False) != (sys.argv[5] == 'true') or
        proven.get('acoustic_tilt_retention', False) != (sys.argv[6] == 'true')):
    raise SystemExit('existing build lane has different input or startup options')
PY
fi
source /opt/ros/humble/setup.bash
export GIT_TERMINAL_PROMPT=0
cmake -S "$lane/src/okvis_ros" -B "$lane/build" \
    "-DCMAKE_INSTALL_PREFIX=$lane/install" -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF \
    -DBUILD_APPS=OFF -DUSE_SYSTEM_BRISK=ON "-DSTAGE2_REUSED_NATIVE_DEPS=$deps" \
    "-Dbrisk_DIR=$work/deps/ethz-brisk-install/lib/cmake/brisk" \
    "-DMETIS_INCLUDE_DIR=$work/deps/metis/usr/include" \
    "-DMETIS_LIBRARY_RELEASE=$metis" "-DMETIS_LIBRARY=$metis" \
    -DCXSPARSE_INCLUDE_DIR=/usr/include/suitesparse -DCMAKE_EXPORT_NO_PACKAGE_REGISTRY=ON
cmake --build "$lane/build" --parallel "${STAGE2_RELATIVE_BUILD_JOBS:-2}"
cmake --install "$lane/build"
