"""Score onboard-eligible T2 poses, map continuity and the no-loop decision separately."""
import sys as _sys
from pathlib import Path as _Path
_ROOT = _Path(__file__).resolve().parents[2]
for _p in (_ROOT / 'tools' / 'score', _ROOT / 'tools' / 'plot'):
    if str(_p) not in _sys.path:
        _sys.path.insert(0, str(_p))

import argparse
import json
import math
from pathlib import Path
import re

from nav_msgs.msg import OccupancyGrid
from octomap_msgs.msg import Octomap
from rclpy.serialization import deserialize_message
from rtabmap_msgs.msg import Info
from std_msgs.msg import String

from audit_b0_live_rtabmap import GRID, INFO, NS, POSE, STATUS, clock_window, rows, stamp_log, task_window
from local_mapping_odom import admitted_stamp, source_ns
from run_b0_rtab_rate_replay import OCTOMAP_3D_TOPIC, PLAY_TOPICS, SONAR_INPUT, SONAR_OUTPUT
from score_rtab_update_rate import bag_at, observed_cell_states


ATE_TARGET_M = .15
DRIFT_TARGET_PCT = 1.


def score_no_loop(accuracy):
    metrics = accuracy['metrics']
    full = accuracy['axis_qualification_coverage']['full_state_pairs']
    a = metrics['se3_aligned_ate']
    r = metrics['rpe_fixed_distance']
    if full == 0:
        return dict(full_state_qualified_samples=0, eligible_for_no_loop=False,
                    reason='no explicitly full-state qualified poses')
    target_m, tolerance_m = r.get('target_distance_m'), r.get('pair_tolerance_m')
    ate_m = a.get('rmse_m')
    drift = r.get('drift_pct', {}).get('rmse')
    passed = (target_m == .5 and tolerance_m == .05 and r.get('drift_pct',{}).get('count',0) > 0
              and ate_m is not None and drift is not None
              and math.isfinite(ate_m) and math.isfinite(drift)
              and 0. <= ate_m <= ATE_TARGET_M and 0. <= drift <= DRIFT_TARGET_PCT)
    return dict(full_state_qualified_samples=full, ate_rmse_m=ate_m, rpe_drift_rmse_pct=drift,
                rpe_pairs=r.get('drift_pct',{}).get('count'), rpe_distance_m=target_m,
                rpe_tolerance_m=tolerance_m, eligible_for_no_loop=passed,
                reason='trajectory meets both numerical targets' if passed else 'trajectory score not qualified or above target')


def timeline_marks(ticks, begin, end):
    order = sorted(set(ticks))
    endpoints = [begin, *order, end]
    return dict(unique_updates=len(order), task_source_hz=len(order)/((end-begin)/NS),
                first_source_s=(order[0]-begin)/NS if order else None,
                last_source_s=(order[-1]-begin)/NS if order else None,
                longest_gap_including_start_and_tail_s=max(b-a for a,b in zip(endpoints,endpoints[1:]))/NS)


def recorded_baselines(group):
    result = []
    for folder in sorted(group.iterdir()):
        if not re.fullmatch(r'T2_svin2_[0-9]{2}',folder.name) or not (folder/'accuracy.json').is_file():
            continue
        a = json.loads((folder/'accuracy.json').read_text())
        s = json.loads((folder/'summary.json').read_text())
        if (a['feedback_source'], a['truth_usage']) != ('svin2','offline scoring only') or not s['capture_complete']:
            raise ValueError(f'improper score provenance in {folder}')
        raw = a.get('raw_full_state_diagnostic', {}).get('rpe_fixed_distance',{}).get('drift_pct',{}).get('rmse')
        result.append(dict(source=folder.name, source_version=s.get('svin2_sha256'),
                           estimate_task_completed=s['trial_run_completed'],
                           reported_tracking_losses=s.get('tracking_loss_count'),
                           planar_xy_ate_rmse_m=a['horizontal_metrics']['xy_aligned_ate_m'].get('rmse'),
                           unqualified_raw_fields_diagnostic_drift_rmse_pct=raw, **score_no_loop(a)))
    return result


def audit(source, replay):
    lo, hi, end, _ = task_window(source)
    run = json.loads((replay/'run_metadata.json').read_text())
    if (Path(run['source']).resolve() != source or set(run['playback_topics']) != {*PLAY_TOPICS, SONAR_INPUT}
            or not run['octomap_3d'] or run['octomap_raytrace']):
        raise ValueError('expected the original T2 source with sensor/estimator-only playback and no ray clearing')
    with bag_at(source) as c:
        permitted = {stamp for _,data in rows(c,STATUS)
                     if (stamp:=admitted_stamp(json.loads(deserialize_message(data,String).data))) is not None
                     and lo<=stamp<=hi}
    with bag_at(replay) as c:
        wall, clock = clock_window(c,lo,hi)
        counts = {}
        for topic in (SONAR_OUTPUT, POSE, OCTOMAP_3D_TOPIC, INFO, GRID):
            counts[topic] = set(stamp_log(c,topic,lo,hi)[0])
        if not counts[POSE] <= permitted or not (counts[GRID] | counts[INFO] | counts[OCTOMAP_3D_TOPIC]) <= counts[POSE]:
            raise ValueError('RTAB publication or private TF lacked exact onboard-admitted pose provenance')
        loops = []
        for _, data in rows(c, INFO):
            msg = deserialize_message(data,Info)
            stamp = source_ns(msg.header.stamp)
            if lo<=stamp<=hi and msg.loop_closure_id > 0:
                loops.append(dict(source_s=(stamp-lo)/NS,ref_id=msg.ref_id,loop_id=msg.loop_closure_id))
        for _, data in rows(c, OCTOMAP_3D_TOPIC):
            msg = deserialize_message(data,Octomap)
            stamp = source_ns(msg.header.stamp)
            if lo<=stamp<=hi and (msg.header.frame_id!='stage3_map' or msg.binary or msg.id!='ColorOcTree'
                                  or not math.isclose(msg.resolution,.1,abs_tol=1e-6) or not len(msg.data)):
                raise ValueError('invalid full-map header, resolution, or payload')
        lattice, previous, changed = None, None, []
        for _, buf in rows(c,GRID):
            m = deserialize_message(buf,OccupancyGrid)
            t = source_ns(m.header.stamp)
            if lo<=t<=hi:
                grid,lattice = observed_cell_states(m,lattice)
                if grid != previous:
                    changed.append(t)
                previous = grid
    base = dict(source=source.name, replay=replay.name,
                source_task_s=(hi-lo)/NS, wall_task_s=wall, source_clock_audit=clock,
                original_qualified_pose_samples=len(permitted),
                pilot_reported_task_tracking_losses=end.get('loss_count'),
                rtabmap_reported_loops=loops,
                counts={t:timeline_marks(ts,lo,hi) for t,ts in counts.items()},
                changed_projection=timeline_marks(changed,lo,hi),
                feedback='svin2', truth_in_mapping=False, path_or_actuation_release=False,
                sonar_usage='separate measured per-beam points only, not native RTAB-Map scan matcher input',
                scope='quarantined transport and continuity diagnostic, no T2 map acceptance')
    base['changed_projection']['task_wall_hz'] = len(set(changed))/wall
    base.update(score_no_loop(json.loads((source/'accuracy.json').read_text())))
    return base


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('source',type=Path)
    ap.add_argument('replay',type=Path)
    ap.add_argument('output',type=Path)
    opts = ap.parse_args()
    source = opts.source.resolve()
    result = audit(source,opts.replay.resolve())
    result.update(ate_target_m=ATE_TARGET_M,rpe_target_pct=DRIFT_TARGET_PCT,
                  completed_capture_audit=recorded_baselines(source.parent))
    with opts.output.open('x') as f:
        f.write(json.dumps(result,indent=2,allow_nan=False)+'\n')


if __name__ == '__main__':
    main()
