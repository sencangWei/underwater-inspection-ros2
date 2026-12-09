"""Quarantined native RTAB-Map replay of a recorded T2 pilot task."""

import argparse
import fcntl
import json
import os
from pathlib import Path
import re
from tempfile import gettempdir

from run_b0_live_rtabmap import RUNTIME
from run_b0_rtab_rate_replay import metadata_counts, run


def original_t2_counts(source):
    manifest = json.loads((source/'summary.json').read_text())
    events = [json.loads(s) for s in (source/'pilot.jsonl').read_text().splitlines()]
    begin = [e for e in events if e.get('event') == 'task_started']
    end = [e for e in events if e.get('event') == 'task_finished']
    if (not re.fullmatch(r'T2_svin2_[0-9]{2}', source.name)
            or manifest.get('case') != 'T2' or manifest.get('feedback_source') != 'svin2'
            or not all(manifest.get(k) is True for k in ('completed', 'capture_complete', 'trial_run_completed'))
            or len(begin) != 1 or len(end) != 1 or begin[0]['source_ns'] >= end[0]['source_ns']
            or any(e.get('feedback_source') != 'svin2' for e in events)):
        raise ValueError('expected a completed estimate-feedback T2 pilot source, not a fixture or a repacked bag')
    return metadata_counts(source/'raw/metadata.yaml')


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('source', type=Path)
    ap.add_argument('output', type=Path)
    ap.add_argument('--domain', required=True, type=int)
    ap.add_argument('--runtime', type=Path, default=RUNTIME)
    args = ap.parse_args()
    if args.domain not in range(1,233) or args.domain in (73,84,217,229,230,231,232):
        ap.error('use a fresh isolated ROS domain')
    source, out, runtime = (p.resolve() for p in (args.source, args.output, args.runtime))
    failed = out.with_name(out.name+'_failed')
    if out.exists() or failed.exists():
        ap.error('use a fresh capture folder')
    if out.is_relative_to(source):
        ap.error('do not write diagnostics inside the source recording')
    if not (runtime/'opt/ros/humble/lib/rtabmap_slam/rtabmap').is_file():
        ap.error('archived RTAB-Map runtime is required')
    # Share the original replay domain lock. This is never a planner feed.
    lock_path = Path(gettempdir())/f'stage3-b0-rtab-replay-{os.getuid()}-{args.domain}.lock'
    with lock_path.open('a') as lock:
        try:
            fcntl.flock(lock.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            ap.error('mapping replay domain already in use')
        ok = run(source,out,runtime,args.domain,'linear-half-2hz',octomap_3d=True,
                 source_validator=original_t2_counts,record_sonar=True)
    if not ok:
        out.rename(failed)
    return 0 if ok else 1


if __name__ == '__main__':
    raise SystemExit(main())
