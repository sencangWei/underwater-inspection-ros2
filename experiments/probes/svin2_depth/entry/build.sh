#!/bin/bash
set -euo pipefail
case "${1:-paper}" in
  paper) export it="$it/paper" ;;
  shore-prior) ;;
  *) echo "use paper or shore-prior" >&2; exit 2 ;;
esac
mkdir -p "$it"
python3 -B "$ip/patch.py"
if [[ ${1:-paper} = shore-prior ]]; then
  patch --batch --fuzz=0 -d "$it/dyn" -p0 < "$ip/shore_prior.patch"
fi
work=/home/awei/underwater-inspection-ros2
docker run -i --rm --network none --user "$(id -u):$(id -g)" -e HOME=/tmp -e PYTHONDONTWRITEBYTECODE=1 -e OPENBLAS_NUM_THREADS=1 -v "$m:$work:ro" -w "$work" -v "$it/dyn:$work/.local/okvis-echo-omni" rov-b0:175 bash -ec 'source /opt/ros/humble/setup.bash;source install/setup.bash;python3 -' <"$ip/build_entry.py" > "$it/build.log" 2>&1 || { grep -E 'error:|fatal|Error:|undefined reference' "$it/build.log" | head -10; tail -9 "$it/build.log" | cut -c1-200; exit 1; }
tail -10 "$it/build.log"|cut -c1-200
