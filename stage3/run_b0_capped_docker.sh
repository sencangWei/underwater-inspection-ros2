#!/usr/bin/env bash
# Run all online mapping and planning consumers in one budgeted process group and IPC namespace.
set -euo pipefail
root=$(cd "$(dirname "$0")/.." && pwd)
cd "$root"
if [[ $# != 2 && ( $# != 3 || $3 != --dynamic ) ]]; then
  echo "Usage: $0 nano|nx|nx-quarter-cell fresh-evidence-directory [--dynamic]" >&2
  exit 2
fi
case "$1" in
  nano) profile=stage3/config/orin_nano_8gb_candidate.yaml ;;
  nx) profile=stage3/config/orin_nx_16gb_candidate.yaml ;;
  nx-quarter-cell) profile=stage3/config/orin_nx_quarter_cell_diagnostic.yaml ;;
  *) echo "Unknown profile: $1" >&2; exit 2 ;;
esac
read -r cpus memory < <(python3 - "$profile" <<'PY'
import sys
import yaml
p = yaml.safe_load(open(sys.argv[1]))
print(p['cpu_cores'], p['memory_gib'])
PY
)
source_dir="$root/evidence/phase3/B0_svin2_live_rtabmap_01"
extra=()
if [[ $# == 3 ]]; then
  source_dir="$root/evidence/phase3/B0_svin2_live_dynamic_02"
  extra=(--dynamic)
fi
out=$(realpath -m "$2")
[[ "$out" = "$root/evidence/phase3/"* && ! -e "$out" && ! -e "${out}_failed" ]]
mkdir "$out"
image=ubuntu@sha256:b000e69a50ff940390233025e7a337fb8469b509e2334fa4d018ac30f3e18cdb
id_args="$(id -u):$(id -g)"
# Expand the single-quoted program inside the container, not in this shell.
# shellcheck disable=SC2016
cmd=(docker run --rm --pull never --network none --user "$id_args"
     --cpus "$cpus" --memory "${memory}g" --memory-swap "${memory}g" --shm-size 1g
     --mount 'type=bind,src=/usr,dst=/usr,readonly'
     --mount 'type=bind,src=/etc/alternatives,dst=/etc/alternatives,readonly'
     --mount 'type=bind,src=/etc/ld.so.cache,dst=/etc/ld.so.cache,readonly'
     --mount 'type=bind,src=/opt/ros/humble,dst=/opt/ros/humble,readonly'
     --mount "type=bind,src=$root,dst=$root,readonly" --mount "type=bind,src=$out,dst=$out"
     --tmpfs '/tmp:rw,nosuid,nodev,exec,size=256m' --workdir "$root"
     --env HOME=/tmp --env OPENBLAS_NUM_THREADS=1 --env OMP_NUM_THREADS=1
     --env PYTHONDONTWRITEBYTECODE=1 --env PYTHONUNBUFFERED=1 "$image"
     /bin/bash -c '
       set -eo pipefail
       source /opt/ros/humble/setup.bash
       p="$PWD/.local/stage3-humble/root"
       export LD_LIBRARY_PATH="$p/opt/ros/humble/lib:$p/opt/ros/humble/lib/x86_64-linux-gnu:$p/usr/lib/x86_64-linux-gnu:$LD_LIBRARY_PATH"
       export AMENT_PREFIX_PATH="$p/opt/ros/humble:$AMENT_PREFIX_PATH"
       export PYTHONPATH="$p/opt/ros/humble/local/lib/python3.10/dist-packages:$p/opt/ros/humble/lib/python3.10/site-packages:$PYTHONPATH"
       exec python3 "$@"
     ' phase35 stage3/run_b0_capped_pipeline.py "$source_dir" "$out" "$profile" --domain 218 "${extra[@]}")
log=$(mktemp)
{
  printf 'host %s\n' "$(uname -a)"
  docker info --format 'docker {{.ServerVersion}} cgroup {{.CgroupVersion}}/{{.CgroupDriver}} hostThreads={{.NCPU}} hostMem={{.MemTotal}}'
  sha256sum "$source_dir"/raw/*.db3
  printf '%q ' "${cmd[@]}"
  printf '\n'
} > "$log"
set +e
"${cmd[@]}" >> "$log" 2>&1
rc=$?
set -e
mv "$log" "$out/run.log"
if (( rc )); then
  mv "$out" "${out}_failed"
fi
exit "$rc"
