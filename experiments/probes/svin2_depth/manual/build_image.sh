#!/usr/bin/env bash
# Rebuild the nmImg1–3 executable from the complete output of manual/build.sh.
# The live launcher separately selects histogramMethod: CLAHE.
set -euo pipefail
if [[ $# != 2 ]]; then
    echo "usage: $0 NEW_OUTPUT_DIR MANUAL_BUILD_DIR" >&2
    exit 2
fi
target=$(realpath -m "$1")
base=$(realpath -e "$2")
cd "$(dirname "$0")/../../../.."
work=/home/awei/underwater-inspection-ros2
test -f "$base/.c-experiment"
echo "af8a058ffc5afa06a0cf7663293a25290d2e38a82d519b1fd1e279044b258879  $base/okvis_node" | sha256sum -c -
echo "0156876ee5641b4b7988b1eaa1c607b82032409054803806d7524f480f1a66ff  $base/wait_camera_exec.py" | sha256sum -c -
mkdir -- "$target"
cp -a -- "$base/." "$target/"
patch --batch --fuzz=0 "$target/Subscriber.cpp" < experiments/probes/svin2_depth/manual/Subscriber.highlight.patch
docker run -i --rm --network none --user "$(id -u):$(id -g)" \
    -e HOME=/tmp -e PYTHONDONTWRITEBYTECODE=1 -e OPENBLAS_NUM_THREADS=1 \
    -v "$PWD:$work:ro" -w "$work" -v "$target:$work/.local/okvis-echo-omni" \
    rov-b0:175 bash -ec 'source /opt/ros/humble/setup.bash; source install/setup.bash; python3 -' <<'PY'
from pathlib import Path
import json
import subprocess
import sys

sys.path.insert(0, str(Path.cwd() / 'stage3/native_sonar'))
import build

out = Path.cwd() / '.local/okvis-echo-omni'
obuild = Path.cwd() / '.local/okvis-optimized/build'
cpp = out / 'Subscriber.cpp'
obj = out / 'Subscriber.cpp.o'
build.compile_cpp(cpp, obj, obuild / 'CMakeFiles/okvis_ros_lib.dir/flags.make', out, defs=('-DB0SONAR_ROS',))
subprocess.run(['ar', 'rs', out / 'libokvis_ros_lib.a', obj], check=True)
program = build.link_program(out, obuild)
manifest = out / 'build.json'
meta = json.loads(manifest.read_text())
meta.update(sha256=build.sha(program), subscriber_sha256=build.sha(cpp))
manifest.write_text(json.dumps(meta, indent=2) + '\n')
PY
echo "21767749b47fc13090c974a7d21844ad3818987fd61395fc25f690a03b32f91b  $target/okvis_node" | sha256sum -c -
cmp "$base/wait_camera_exec.py" "$target/wait_camera_exec.py"
