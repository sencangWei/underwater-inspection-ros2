#!/usr/bin/env bash
set -euo pipefail
id=$1
export ENTRY_CURRENT=$2 ENTRY_DURATION=$3 build=$4 ENTRY_MANUAL=${5:-0}
[[ $id =~ ^wi[A-Za-z0-9]+$ && -s $build/okvis_node && -z "$(docker ps -q --filter name=b0-)" ]]
dir=$f"navclip_"$id
[[ ! -e $dir && ! -e ${dir}_failed ]]
mkdir "$nt/$id" "$ie/$id"
python3 -B "$ip/fixture.py"
cp "$it/runner.py" "$it/survey.py" "$it/sim.sh" "$ie/$id/"
sha256sum "$build/okvis_node" >"$ie/$id/program.txt"
bash "$it/sim.sh" "$id" "$ENTRY_DURATION" >"$ie/$id/job.log" 2>&1 &
pid=$!
for i in {1..145}; do
 if [[ -e $dir/pilot.jsonl ]] && grep -q 'release_ack' "$dir/pilot.jsonl"; then
    bash "$ar/current.sh" b0-quad-live > "$ie/$id/runtime" || :
    break
 fi
 if ! kill -0 "$pid" 2>/dev/null; then break;fi
 sleep .4
done
wait "$pid" || :
tail -1 "$ie/$id/job.log"
if test ! -d "$dir";then dir=$dir"_failed";fi
if test -f "$dir/pilot.jsonl";then tail -1 "$dir/pilot.jsonl"|cut -c1-155;fi
if test -f "$dir/run.log";then grep -Ei 'B0_ENTRY_DRY|B0_ENTRY_READY|B0_ENTRY_WAIT|B0_C_REFERENCE_INVALID|clock_stale_or' "$dir/run.log"|tail -5|cut -c1-355 || :;fi
date +%T
[[ -s "$dir/raw/metadata.yaml" ]] && grep -Eq 'entry_end|run_finished' "$dir/pilot.jsonl"
