import json
from pathlib import Path
import subprocess
import sys

import pytest

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from score_hold_smoke import score


NS=1_000_000_000


def sample(t,mode,reason,ne=(1.,0.),v=(0.,0.)):
    return dict(event='hold_sample',source_ns=t,feedback_source='truth',mode=mode,reason=reason,
                ne_m=ne,velocity_ne_mps=v,lock_ne_m=(1.,0.),lock_stamp_ns=NS,
                depth_m=2.5,yaw_rad=0.,wrench_frd=[0.,0.,0.,0.],
                reset_integrators=reason=='locked_on_release',translation_permitted=mode in ('return','hold'))


def log_rows():
    rows=[sample(NS,'brake','locked_on_release',v=(.34,.0)),
          sample(NS+200_000_000,'brake','braking',ne=(1.10,0.)),
          sample(NS+400_000_000,'return','returning',ne=(1.17,0.),v=(.02,.0)),
          sample(NS+600_000_000,'return','returning',ne=(1.09,0.))]
    rows += [sample(2*NS-200_000_000+i*200_000_000,'hold','holding',ne=(1.04-i*.0003,0.))
             for i in range(51)]
    end=rows[-1]['source_ns']
    rows += [dict(event='task_finished',source_ns=end,feedback_source='truth',task_reference_completed=True),
             dict(event='run_finished',source_ns=end+NS,feedback_source='truth',task_reference_completed=True)]
    return rows


def write_log(folder, rows):
    (folder/'pilot.jsonl').write_text(''.join(json.dumps(row)+'\n' for row in rows))


def test_score_distinct_brake_return_hold_and_ten_seconds(tmp_path):
    write_log(tmp_path,log_rows())
    result=score(tmp_path)
    assert result['passed']
    assert result['feedback_horizontal_speed_at_latch_mps']==.34
    assert result['brake_to_first_return_s']==.4
    assert result['overshoot_at_first_return_m']==pytest.approx(.17)
    assert result['release_to_hold_s']==.8
    assert result['continuous_hold_s']==10
    assert result['max_hold_horizontal_error_m']==pytest.approx(.04)
    assert result['final_hold_horizontal_error_m']==pytest.approx(.025)


def test_missing_coverage_false_even_if_elapsed_time_reaches_ten(tmp_path):
    rows=log_rows()
    del rows[18]
    write_log(tmp_path,rows)
    result=score(tmp_path)
    assert not result['passed']
    assert result['continuous_hold_s']<10


def test_invalid_nonlinear_mode_transition_rejected(tmp_path):
    rows=log_rows()
    rows[3]['mode']='brake'
    write_log(tmp_path,rows)
    assert not score(tmp_path)['checks']['ordered_brake_return_hold']


def test_never_treat_mixed_feedback_as_truth_smoke(tmp_path):
    rows=log_rows()
    rows[1]['feedback_source']='svin2'
    write_log(tmp_path,rows)
    with pytest.raises(ValueError,match='only explicit truth'):
        score(tmp_path)


def test_score_partial_run(tmp_path):
    write_log(tmp_path,log_rows()[:-1])
    assert not score(tmp_path)['passed']


def test_cli_reports_failure_without_overwriting_evidence(tmp_path):
    write_log(tmp_path,log_rows()[:-1])
    output=tmp_path/'summary.json'
    cli=[sys.executable,str(Path(__file__).resolve().parents[1]/'score_hold_smoke.py'),
         str(tmp_path),'--out',str(output)]
    assert subprocess.run(cli,check=False).returncode==1
    assert not json.loads(output.read_text())['passed']
    output.write_text('prior evidence')
    assert subprocess.run(cli,check=False,capture_output=True).returncode!=0
    assert output.read_text()=='prior evidence'



def test_does_not_count_time_when_return_direction_is_blocked(tmp_path):
    rows=log_rows()
    rows[8]['translation_permitted']=False
    write_log(tmp_path,rows)
    assert not score(tmp_path)['checks']['continuous_hold_at_least_10_s']



def test_svin2_scores_only_explicit_estimated_feedback(tmp_path):
    rows=log_rows()
    for row in rows:
        row['feedback_source']='svin2'
    write_log(tmp_path,rows)
    result=score(tmp_path,feedback_source='svin2')
    assert result['passed'] and result['feedback_source']=='svin2'
    assert 'not independent physical evaluation' in result['metric_frame']


def test_svin2_neutral_cycle_is_not_continuous_hold_even_with_small_sample_gap(tmp_path):
    rows=log_rows()
    for row in rows:
        row['feedback_source']='svin2'
    t=rows[20]['source_ns']
    gap=dict(event='pose_gap_neutral', source_ns=t+20_000_000, feedback_source='svin2',
             wrench_frd=[0.,0.,-1.,0.])
    resumed=dict(event='pose_gap_recovered', source_ns=t+40_000_000, feedback_source='svin2',
                 pause_ns=20_000_000)
    rows[21:21]=[gap,resumed]
    write_log(tmp_path,rows)
    result=score(tmp_path,feedback_source='svin2')
    assert not result['passed'] and result['continuous_hold_s']<10
    assert result['pose_gap_neutral_cycles']==result['pose_gap_recoveries']==1
    gap['wrench_frd'][0]=1.
    write_log(tmp_path,rows)
    with pytest.raises(ValueError,match='without horizontal or yaw wrench'):
        score(tmp_path,feedback_source='svin2')


def test_provisional_brake_and_source_aligned_lock_are_distinct(tmp_path):
    rows=log_rows()
    rows[0]['source_ns']=NS+100_000_000
    provisional=sample(NS+20_000_000,'brake','awaiting_release_pose')
    provisional.update(lock_stamp_ns=None,lock_ne_m=None,joy_stamp_ns=NS)
    rows.insert(0,provisional)
    write_log(tmp_path,rows)
    result=score(tmp_path)
    assert result['passed']
    assert result['first_brake_source_ns']==NS+20_000_000
    assert result['lock_latch_source_ns']==NS+100_000_000
    assert result['brake_to_first_return_s']==.38
