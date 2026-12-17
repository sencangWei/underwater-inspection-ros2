#!/bin/bash
# B0 manual Demo launcher.
#   demo.sh sim     start the Stonefish simulation (detached, 300 features)
#   demo.sh rviz    start the two RViz windows (point cloud + voxel grid)
#   demo.sh web     start the manual web bridge (127.0.0.1:18753)
#   demo.sh all     sim + rviz + web
#   demo.sh status  show containers, run number, RViz window count
#   demo.sh stop    stop the simulation and UI containers
set -euo pipefail
cd "$(dirname "$0")/../.."

sim() {
    if [ "$(docker inspect -f '{{.State.Running}}' b0-manual 2>/dev/null)" = "true" ]; then
        echo "Simulation already running (run $(cat ~/b0-logs/current-manual 2>/dev/null))."
        return 0
    fi
    docker rm -f b0-manual b0-manual-web >/dev/null 2>&1 || true
    setsid nohup bash scripts/handoff/manual.sh native warm-realtime 10 \
        > ~/b0-logs/manual-$(date +%H%M%S)-launch.log 2>&1 < /dev/null &
    disown
    for i in $(seq 1 60); do
        docker inspect b0-manual >/dev/null 2>&1 && break
        sleep .5
    done
    sleep 2
    echo "Stonefish demo run $(cat ~/b0-logs/current-manual)."
}

rviz() { bash scripts/handoff/rviz.sh cloud voxel; echo "RViz: cloud + voxel."; }
web()  { docker rm -f b0-manual-web >/dev/null 2>&1 || true; bash scripts/handoff/manual-web.sh; echo "Web bridge: http://127.0.0.1:18753"; }

wait_ready() {
    for i in $(seq 1 120); do
        n=$(cat ~/b0-logs/current-manual 2>/dev/null || true)
        if [ -n "$n" ] && grep -q task_started \
            ~/underwater-inspection-ros2/evidence/local-b0/B0_svin2_rear_pillar_survey_${n}/pilot.jsonl 2>/dev/null; then
            echo "Run $n READY."
            echo "  keyboard: B0-Teleop.cmd   web: http://127.0.0.1:18753"
            return 0
        fi
        sleep 2
    done
    echo "Simulation not ready within 240 s (check B0-Status.cmd)."
    return 1
}

status() {
    docker ps --format '{{.Names}} {{.Status}}' | grep -E 'b0-manual|b0-map-rviz' || true
    echo "run=$(cat ~/b0-logs/current-manual 2>/dev/null || echo none)"
    echo "rviz windows=$(pgrep -af 'rviz2 -d' | wc -l)"
}

stop() {
    docker stop -t 2 b0-manual b0-manual-web b0-map-rviz >/dev/null 2>&1 || true
    echo "Stopped simulation and UI."
}

case "${1:-all}" in
    sim) sim ;;
    rviz) rviz ;;
    web) web ;;
    all) sim; rviz; web ;;
    wait) wait_ready ;;
    status) status ;;
    stop) stop ;;
    *) echo "usage: demo.sh {sim|rviz|web|all|wait|status|stop}" >&2; exit 2 ;;
esac