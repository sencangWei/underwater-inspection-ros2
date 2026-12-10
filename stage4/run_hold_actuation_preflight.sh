#!/usr/bin/env bash
set -eo pipefail
root=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
cd "$root"
source scripts/env.sh
export STAGE1_BRIDGE_BUILD_ROOT="$root/.local/stage2-sample-clock"
source stage1/bridge/setup.sh
export ROS_DOMAIN_ID=206 ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_fastrtps_cpp STAGE2_SAMPLE_CLOCK=1
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
fixture=$(realpath "${1:?fixed B0 snapshot directory required}")
out=$(realpath -m "${2:?new evidence directory required}")
test ! -e "${out}_failed"
if [[ -n $(ros2 node list --no-daemon --spin-time 1) ]]; then
  echo 'Calibration DDS domain 206 is not empty' >&2
  exit 1
fi
mkdir "$out"
export ROS_LOG_DIR="$out/ros"
cp -a "$fixture" "$out/config_snapshot"
cp install/share/stonefish_description/data/robots/bluerov2/config/dynamics_params.yaml "$out/config_snapshot"
cp install/share/stonefish_description/data/robots/bluerov2/config/TAM.yaml "$out/config_snapshot"
cp install/share/stonefish_control/config/bluerov2/hybrid_controller.yaml "$out/config_snapshot"
cp stage4/measure_hold_actuation.py "$out/config_snapshot"
python3 - "$out/config_snapshot" <<'PY'
from pathlib import Path
import sys
import xml.etree.ElementTree as ET
p=Path(sys.argv[1])
assert ET.parse(p/'robot.scn').find('.//robot').get('fixed')=='true'
world=ET.parse(p/'world.scn')
for e in world.getroot().iter():
    for a,v in e.attrib.items():
        f=p/Path(v).name
        if v.startswith('/') and f.is_file():
            e.set(a,str(f))
world.write(p/'world.scn',encoding='utf-8',xml_declaration=True)
robot=ET.parse(p/'robot.scn')
for e in robot.getroot().iter('mesh'):
    v=e.get('filename','')
    if Path(v).name in ('prop_cw.obj','prop_ccw.obj'):
        e.set('filename',str(p/Path(v).name))
robot.write(p/'robot.scn',encoding='utf-8',xml_declaration=True)
PY
pids=()
cleanup() {
  status=$?
  trap - EXIT
  for p in "${pids[@]}"; do kill -TERM "$p" 2>/dev/null || true; done
  for p in "${pids[@]}"; do
    ret=0
    wait "$p" || ret=$?
    printf 'pid=%s exit=%s\n' "$p" "$ret" >> "$out/process-exit.log"
  done
  if (( status )); then mv "$out" "${out}_failed"; fi
  exit "$status"
}
trap cleanup EXIT
bridge="$STAGE1_BRIDGE_BUILD_ROOT/bridge-install/lib/stonefish_ros2"
"$bridge/stonefish_simulator_nogpu" "$root/install/share/stonefish_description" "$out/config_snapshot/world.scn" 100.0 --ros-args -r __ns:=/stage4_calibration -p use_sim_time:=true > "$out/physics.log" 2>&1 &
pids+=($!)
"$root/install/lib/stonefish_thruster_manager/thruster_allocator" --ros-args \
    -r __ns:=/bluerov2 -p vehicle_name:=bluerov2 -p use_sim_time:=true \
    -p update_rate:=50.0 -p timeout:=1.0 -p max_thrust:=20.68 > "$out/allocator.log" 2>&1 &
pids+=($!)
python3 stage2/feedback_contract_node.py --feedback-source truth --truth-comparison --trace "$out/feedback.jsonl" > "$out/router.log" 2>&1 &
pids+=($!)
python3 stage4/measure_hold_actuation.py "$out/config_snapshot" "$out" > "$out/run.log" 2>&1
tee -a "$out/run.log" < "$out/summary.json"
