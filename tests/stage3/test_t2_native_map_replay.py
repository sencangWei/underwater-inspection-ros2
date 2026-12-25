import json
from pathlib import Path
import sys

import pytest

pytest.importorskip('rtabmap_msgs.msg')
sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "stage3"))
from audit_t2_native_map_replay import score_no_loop, timeline_marks
from run_t2_native_map_replay import original_t2_counts


def score_input(full_count, full_drift=None, ate=None, distance=.5):
    return dict(axis_qualification_coverage=dict(full_state_pairs=full_count),
                metrics=dict(se3_aligned_ate=dict(rmse_m=ate),
                             rpe_fixed_distance=dict(target_distance_m=distance,pair_tolerance_m=.05,
                                                     drift_pct=dict(count=1,rmse=full_drift))),
                raw_full_state_diagnostic=dict(rpe_fixed_distance=dict(drift_pct=dict(rmse=.2))))


def test_planar_only_proxy_can_never_pass_formal_no_loop():
    assert not score_no_loop(score_input(0,.2,.1))['eligible_for_no_loop']


def test_no_loop_requires_prespecified_distance_and_both_score_limits():
    assert score_no_loop(score_input(5,.8,.13))['eligible_for_no_loop']
    assert not score_no_loop(score_input(5,1.02,.13))['eligible_for_no_loop']
    assert not score_no_loop(score_input(5,.9,.16))['eligible_for_no_loop']
    assert not score_no_loop(score_input(5,.9,.13,distance=1.))['eligible_for_no_loop']


def test_update_gaps_include_tail_and_do_not_double_count_header_stamps():
    sec=1_000_000_000
    marks=timeline_marks([2*sec,2*sec,3*sec],sec,6*sec)
    assert marks == dict(unique_updates=2,task_source_hz=.4,first_source_s=1.,last_source_s=2.,
                         longest_gap_including_start_and_tail_s=3.)
    assert timeline_marks([],sec,6*sec)['longest_gap_including_start_and_tail_s']==5.


def test_t2_validator_rejects_truth_route_or_incomplete_task(tmp_path):
    source=tmp_path/'T2_svin2_19'
    (source/'raw').mkdir(parents=True)
    summary=source/'summary.json'
    pilot=source/'pilot.jsonl'
    (source/'raw/metadata.yaml').write_text('rosbag2_bagfile_information: {topics_with_message_count: []}\n')
    info=dict(case='T2',feedback_source='svin2',completed=True,capture_complete=True,trial_run_completed=True)
    summary.write_text(json.dumps(info))
    start=dict(event='task_started',source_ns=1,feedback_source='svin2')
    end=dict(event='task_finished',source_ns=2,feedback_source='svin2')
    pilot.write_text('\n'.join(map(json.dumps,(start,end))))
    assert original_t2_counts(source)=={}
    pilot.write_text(json.dumps(start)+'\n')
    with pytest.raises(ValueError,match='completed estimate-feedback T2'):
        original_t2_counts(source)
    end['feedback_source']='truth'
    pilot.write_text('\n'.join(map(json.dumps,(start,end))))
    with pytest.raises(ValueError,match='completed estimate-feedback T2'):
        original_t2_counts(source)
