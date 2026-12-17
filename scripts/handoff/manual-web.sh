#!/bin/bash
set -eu
cd ~/underwater-inspection-ros2
n=$(cat ~/b0-logs/current-manual)
docker run --name b0-manual-web --rm -d --network host --user "$(id -u):$(id -g)" -v "$PWD:/work:ro" -v "$HOME/b0-logs/manual-$n:/manual" -w /work/stage3 -e HOME=/tmp rov-b0:175 python3 manual_web.py "/work/evidence/local-b0/B0_svin2_rear_pillar_survey_$n"
