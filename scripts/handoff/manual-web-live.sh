#!/bin/bash
# Manual web bridge for a running live clear-water chain (--manual) run.
# usage: manual-web-live.sh evidence/phase3/<run>
set -eu
cd ~/underwater-inspection-ros2
run="${1:?usage: manual-web-live.sh evidence/phase3/<run>}"
docker rm -f b0-manual-web >/dev/null 2>&1 || true
docker run --name b0-manual-web --rm -d --network host --user "$(id -u):$(id -g)" \
  -v "$PWD:/work:ro" -v "$PWD/.local/manual-live:/manual" -w /work/stage3 -e HOME=/tmp \
  rov-b0:175 python3 manual_web.py "/work/$run"
echo "manual web on http://127.0.0.1:18753"