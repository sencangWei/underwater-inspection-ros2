#!/bin/bash
set -eu
cd ~/underwater-inspection-ros2
if docker inspect b0-manual >/dev/null 2>&1; then echo "Manual simulation already running"; exit 0; fi
n=191
while compgen -G "evidence/local-b0/*_${n}*" >/dev/null || test -e "$HOME/b0-logs/manual-$n"; do n=$((n+1)); done
bus="$HOME/b0-logs/manual-$n"
mkdir "$bus"
echo "$n" > "$HOME/b0-logs/current-manual"
sed '/if guarded==.detour.:$/a\                    from manual_sim import configure as manual_setup\n                    pilot.TASK_SECONDS=600\n                    return pilot.main(setup_position=manual_setup)' stage3/rear_pillar_survey_reference.py > "$bus/reference.py"
sed '/^            timeout_s = (task_s+90)/i\            task_s = 600' stage3/run_b0_multiview_survey.py > "$bus/run.py"
if [[ ${1:-} == native ]]; then
  sed -i "/graphics_env\['STAGE1_SPECTATOR_HZ'\] = str(args.pipe_display_hz)/a\        graphics_env['STAGE1_CAPTURE_ONLY'] = '0'" "$bus/run.py"
  sed -i "/if label == 'stonefish' and graphics_env:/a\            cmd = [*cmd[:4], '1280', '720', *cmd[6:]]" "$bus/run.py"
  touch "$bus/native"
  if [[ ${2:-} == warm-realtime ]]; then
    python3 scripts/handoff/manual_realtime.py "$bus/run.py" "${3:-10}"
    if [[ $(nproc) == 20 ]] && docker inspect b0-map-rviz >/dev/null 2>&1; then
      docker update --cpuset-cpus 14-19 b0-map-rviz >/dev/null
    fi
    docker run --rm --network none --user "$(id -u):$(id -g)" -v "$bus:/manual" -v "$PWD/scripts/handoff/manual_pace.cpp:/pace.cpp:ro" rov-b0:175 g++ -shared -fPIC -O2 /pace.cpp -ldl -o /manual/pace.so
  elif [[ ${2:-} == realtime ]]; then
    # native-realtime uses Stonefish's default factor. The diagnostic override rejects 1.0.
    sed -i -e 's/if args.pipe_demo_paced_build or args.pillar_half_rate:/if args.pipe_demo_paced_build:/' \
        -e "s/env\['STAGE4_SIM_WALL_PACE'\] = f'{args.sweep_pace:.3f}'/env.pop('STAGE4_SIM_WALL_PACE', None)/" \
        -e 's/pillar_wall_pace={args.sweep_pace:.2f}/pillar_wall_pace=1.00/' "$bus/run.py"
    grep -q "env.pop('STAGE4_SIM_WALL_PACE'" "$bus/run.py"
    touch "$bus/native-realtime"
  fi
fi
python3 - "$bus/run.py" <<'PY35'
from pathlib import Path
import sys
p=Path(sys.argv[1]); s=p.read_text()
old="""        if args.b0_clahe:
            app=conf/'svin2-application.yaml'
            data=app.read_text()
"""
new=old+"""            if data.count('maxNoKeypoints: 400')!=1:
                raise ValueError('unexpected manual feature budget')
            data=data.replace('maxNoKeypoints: 400','maxNoKeypoints: 300')
"""
if "maxNoKeypoints: 300" not in s:
    assert s.count(old)==1, 'unexpected runner layout'
    s=s.replace(old,new)
import os
cand=os.environ.get('B0_SCHED_BIN')
if cand:
    old2="""        if args.b0_live_orbit:
            from native_fls.online import verified_orbit
            binary, manifest = verified_orbit(HERE.parent/'.local/b0-fls-front', trial_dir, manifest)
            runner.NATIVE = binary
"""
    assert s.count(old2)==1, 'unexpected orbit block'
    s=s.replace(old2, old2+f"        runner.NATIVE = Path({cand!r})\n")
if os.environ.get('B0_SCHED_TRACE')=='1':
    s = "import os as _os\n_os.environ['STAGE2_VIO_SCHED_TRACE']='1'\n" + s
p.write_text(s)
PY35
grep -q manual_setup "$bus/reference.py"
grep -q 'task_s = 600' "$bus/run.py"
sed 's@--init --network none@--init --network none --sig-proxy=false --name b0-manual -v "$BUS:/manual" -v "$BUS/reference.py:$work/stage3/rear_pillar_survey_reference.py:ro" -v "$BUS/run.py:$work/stage3/run_b0_multiview_survey.py:ro"@' ~/b0-wsl > "$bus/launch"
export BUS="$bus"
echo "Manual simulation $n"
bash "$bus/launch" "$n" > "$bus/sim.log" 2>&1 &
pid=$!
trap 'docker stop -t 2 b0-manual-web >/dev/null 2>&1 || true' EXIT
for i in {1..50}; do docker inspect b0-manual >/dev/null 2>&1 && break; sleep .2; done
if [[ ${1:-} == native ]]; then
  run="evidence/local-b0/B0_svin2_rear_pillar_survey_$n"
  if [ "${B0_NO_UI:-0}" != "1" ]; then (for i in {1..40}; do docker inspect b0-manual >/dev/null 2>&1 && break; sleep .5; done
   docker exec -d b0-manual bash -c "source scripts/env.sh; export ROS_DOMAIN_ID=211 ROS_LOCALHOST_ONLY=1; cd stage3; python3 -c 'import manual_sim; manual_sim.camera()' > /manual/cam.log 2>&1"
   bash scripts/handoff/manual-web.sh
   bash scripts/handoff/rviz.sh cloud voxel) > "$bus/ui.log" 2>&1 & fi
  (for i in {1..80}; do
    if grep -q task_started "$run/pilot.jsonl" 2>/dev/null; then
      sleep 6
      if test -f "$run/run.log"; then python3 ~/b0-logs/camera.py "$run/run.log"; fi
      exit
    fi
    sleep 1
  done) >"$bus/camera.log" 2>&1 &
else
docker exec -d b0-manual bash -c 'source scripts/env.sh; export ROS_DOMAIN_ID=211 ROS_LOCALHOST_ONLY=1; python3 stage3/manual_sim.py > /manual/cam.log 2>&1'
if test -f stage3/manual_web.py; then bash scripts/handoff/manual-web.sh; fi
fi
wait "$pid" || { tail -12 "$bus/sim.log"; exit 1; }
