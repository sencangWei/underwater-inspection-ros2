from math import atan2, hypot
from pathlib import Path
import sys

import pytest
import yaml


sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "stage3"))
from t5_current_driver import ACK_TIMEOUT_NS, NS, SOURCE_CONFIG, CurrentSchedule, profile_for, velocity_at
from run_b0_multiview_survey import main


def test_frozen_profile_allows_run_snapshot_fields_but_not_optics_or_flow_changes(tmp_path):
    config = yaml.safe_load(SOURCE_CONFIG.read_text())
    condition = tmp_path/'condition.yaml'
    config['camera_profile'] = '720p'
    config['spawn_ned_m'] = [-5.15, 0., 2.5]
    condition.write_text(yaml.safe_dump(config))
    assert profile_for(condition) == config['current']
    for changed in ({'case':'B0'}, {'jerlov':.10}, {'current':dict(config['current'], variation='speed')}):
        condition.write_text(yaml.safe_dump(dict(config, **changed)))
        with pytest.raises(ValueError, match='canonical joint'):
            profile_for(condition)


def test_current_uses_task_source_clock_and_varies_speed_and_bearing():
    profile = profile_for(SOURCE_CONFIG)
    schedule = CurrentSchedule(profile)
    start = 20*NS+45
    assert schedule.request(start, True) is None
    schedule.start(start)
    schedule.start(start+100_000_000)
    assert schedule.request(start-1, True) is None
    assert schedule.request(start, False) is None
    issued = []
    for index in range(121):
        stamp = start+index*100_000_000
        request = schedule.request(stamp,True)
        assert request == (index, velocity_at(profile,index/10.))
        assert schedule.request(stamp+1,True) is None
        assert schedule.acknowledge(stamp+2,request[1]) == (index,stamp)
        issued.append(request[1])
    assert hypot(*issued[0][:2]) == pytest.approx(.30)
    assert len({round(hypot(*v[:2]),5) for v in issued}) > 4
    assert len({round(atan2(v[1],v[0]),5) for v in issued}) > 4


def test_unmatched_applied_input_does_not_extend_t5_ack_deadline():
    schedule = CurrentSchedule(profile_for(SOURCE_CONFIG))
    start = NS
    schedule.start(start)
    index, vector = schedule.request(start,True)
    assert schedule.acknowledge(start+5,(0.,0.,0.)) is None
    assert schedule.acknowledge(start+10,vector) == (index,start)
    assert schedule.request(start+ACK_TIMEOUT_NS+10,False) is None
    with pytest.raises(RuntimeError, match='acknowledgement timed out'):
        schedule.request(start+ACK_TIMEOUT_NS+11,True)


@pytest.mark.parametrize('flags', [[], [
    '--flat-avoidance','--flat-swept-clearance','--flat-known-fixture',
    '--pipe-camera-height','720','--pipe-demo-paced-build','unused.json','--pipe-bay-light-recording',
]])
def test_t5_is_explicit_full_raw_known_fixture_only(monkeypatch,capsys,flags):
    monkeypatch.setattr(sys,'argv',['run_b0_multiview_survey.py','--t5',*flags])
    with pytest.raises(SystemExit) as error:
        main()
    assert error.value.code == 2
    assert 'requires --flat-known-fixture and full raw stereo recording' in capsys.readouterr().err
