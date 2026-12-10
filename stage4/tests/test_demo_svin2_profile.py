import json
from collections import OrderedDict
from pathlib import Path
import sys
from types import SimpleNamespace

import pytest
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from demo_svin2_profile import (apply_svin2_demo_budget, brief_pose_gap, pending_pose_notice,
                                recovered_pose_gap)
from run_b0_hold_smoke import PHASE2, limit_physics_workers, scale_intrinsics
from xml.etree import ElementTree as ET


@pytest.mark.parametrize(('interval_ns','accepted'),[(120_000_004,True),(120_000_009,False),(130_000_000,False)])
def test_release_bracket_preserves_raw_source_stamps_with_simulator_roundoff(interval_ns,accepted):
    pytest.importorskip('rclpy')
    from hold_smoke_pilot import HoldSmoke

    edge=19_859_261_204_533_003
    lo=edge-80_000_003
    hi=lo+interval_ns
    def odom(x):
        return SimpleNamespace(pose=SimpleNamespace(pose=SimpleNamespace(
            position=SimpleNamespace(x=x,y=0.),orientation=SimpleNamespace(x=0.,y=0.,z=0.,w=1.))))
    status=dict(clock_map_id='same',feedback_source='svin2',truth_comparison=False,
                horizontal_valid=True,time_status='valid')
    pilot=SimpleNamespace(args=SimpleNamespace(feedback_source='svin2'),health={lo:status,hi:status},
                          odom={lo:odom(0.),hi:odom(1.)},pressures={edge-70_000_000:2.5})
    pilot.selected_status=lambda row: HoldSmoke.selected_status(pilot,row)
    pose,age,stamps=HoldSmoke.alignment(pilot,edge,'same')
    if accepted:
        assert stamps==(lo,hi) and age==70_000_000 and pose.stamp_ns==edge
        assert pose.ne_m[0]==pytest.approx((edge-lo)/interval_ns)
    else:
        assert (pose,age,stamps)==(None,None,None)


def test_limits_preserve_raw_raster_clock_and_four_sensor_flags(tmp_path):
    cfg = tmp_path / 'svin2-application.yaml'
    text = scale_intrinsics((PHASE2/'sim-intended-imu-density.yaml').read_text(),720)
    cfg.write_text(text)
    before = yaml.safe_load(text.removeprefix('%YAML:1.0\n'))
    apply_svin2_demo_budget(tmp_path)
    actual = yaml.safe_load(cfg.read_text().removeprefix('%YAML:1.0\n'))
    before['numKeyframes'] = 3
    before['ceres_options']['maxIterations'] = 4
    before['detection_options']['maxNoKeypoints'] = 160
    assert actual == before
    assert (tmp_path/'demo_estimator_budget.json').is_file()


def test_cannot_silently_apply_to_480p(tmp_path):
    cfg = tmp_path / 'svin2-application.yaml'
    text = (PHASE2/'sim-intended-imu-density.yaml').read_text()
    cfg.write_text(text)
    with pytest.raises(ValueError, match='1280x720'):
        apply_svin2_demo_budget(tmp_path)
    assert cfg.read_text() == text


def test_two_iterations_explicitly_freeze_minimum_and_maximum(tmp_path):
    cfg = tmp_path / 'svin2-application.yaml'
    cfg.write_text(scale_intrinsics((PHASE2/'sim-intended-imu-density.yaml').read_text(),720))
    apply_svin2_demo_budget(tmp_path, iteration_limit=2)
    text = cfg.read_text()
    assert 'minIterations: 2' in text and 'maxIterations: 2' in text
    assert 'timeLimit: 0.035' in text


def test_explicit_half_estimator_is_labelled_as_not_native_720p(tmp_path):
    cfg = tmp_path / 'svin2-application.yaml'
    text = scale_intrinsics((PHASE2/'sim-intended-imu-density.yaml').read_text(),720)
    cfg.write_text(scale_intrinsics(text,360,estimator_resize=True,raw_height=720))
    with pytest.raises(ValueError,match='configured'):
        apply_svin2_demo_budget(tmp_path)
    apply_svin2_demo_budget(tmp_path,half_estimator=True)
    profile = json.loads((tmp_path/'demo_estimator_budget.json').read_text())
    assert profile['raster'] == [640,360] and profile['raw_raster'] == [1280,720]
    assert profile['resize_factor'] == .5


def test_two_keyframes_only_changes_the_demo_keyframe_budget(tmp_path):
    cfg = tmp_path / 'svin2-application.yaml'
    original = scale_intrinsics((PHASE2/'sim-intended-imu-density.yaml').read_text(),720)
    cfg.write_text(original)
    apply_svin2_demo_budget(tmp_path, keyframe_limit=2)
    actual = yaml.safe_load(cfg.read_text().removeprefix('%YAML:1.0\n'))
    expected = yaml.safe_load(original.removeprefix('%YAML:1.0\n'))
    expected['numKeyframes'] = 2
    expected['ceres_options']['maxIterations'] = 4
    expected['detection_options']['maxNoKeypoints'] = 160
    assert actual == expected


def test_keypoint_probe_changes_only_the_per_eye_cap_relative_to_demo(tmp_path):
    cfg = tmp_path / 'svin2-application.yaml'
    original = scale_intrinsics((PHASE2/'sim-intended-imu-density.yaml').read_text(),720)
    cfg.write_text(original)
    apply_svin2_demo_budget(tmp_path)
    baseline = yaml.safe_load(cfg.read_text().removeprefix('%YAML:1.0\n'))
    (tmp_path/'demo_estimator_budget.json').unlink()
    cfg.write_text(original)
    apply_svin2_demo_budget(tmp_path, keypoint_limit=120)
    actual = yaml.safe_load(cfg.read_text().removeprefix('%YAML:1.0\n'))
    baseline['detection_options']['maxNoKeypoints'] = 120
    assert actual == baseline
    assert actual['camera_params']['camera_rate'] == 10


def test_neutral_join_is_new_inside_age_same_epoch_and_exact_status_only():
    status = dict(source_ns=90, clock_map_id='same', feedback_source='svin2', truth_comparison=False,
                  horizontal_valid=True, time_status='valid', reason='selected_source_admitted')
    assert pending_pose_notice(status, 100, 'same', 85, False, 15)
    assert not pending_pose_notice(status, 100, 'same', 85, True, 15)
    assert not pending_pose_notice(status, 106, 'same', 85, False, 15)
    assert not pending_pose_notice(status, 100, 'different', 85, False, 15)
    assert not pending_pose_notice(status, 100, 'same', 90, False, 15)
    assert not pending_pose_notice(dict(status, horizontal_valid=False), 100, 'same', 85, False, 15)


def test_720p_pose_gap_only_allows_recent_verified_expiry_and_one_frame_recovery():
    ms = 1_000_000
    old,now,age = (n*ms for n in (1000,1260,250))
    common = dict(clock_map_id='same', feedback_source='svin2', truth_comparison=False)
    valid = dict(common, reason='selected_source_admitted', horizontal_valid=True, time_status='valid')
    before = dict(valid, source_ns=old, source_clock_ns=1250*ms)
    stale = dict(common, reason='stale_source_stamp', time_reason='stale_source_stamp',
                 horizontal_valid=False, time_status='invalid', source_ns=old, source_clock_ns=now)
    assert brief_pose_gap(before,now,'same',old,age)
    assert brief_pose_gap(stale,now,'same',old,age)
    for wrong in (dict(stale, reason='estimator_reported_invalid'), dict(stale, time_reason='clock_wall_expired'),
                  dict(stale, clock_map_id='reset'), dict(stale, source_ns=old-1),
                  dict(stale, truth_comparison=True), dict(stale, source_clock_ns=now+1)):
        assert not brief_pose_gap(wrong,now,'same',old,age)
    assert not brief_pose_gap(before,1250*ms,'same',old,age)
    assert not brief_pose_gap(stale,1280*ms+1,'same',old,age)
    assert not brief_pose_gap(dict(before, source_clock_ns=1229*ms),now,'same',old,age)

    new = 1100*ms
    status = dict(valid, source_ns=new, source_clock_ns=1280*ms)
    assert recovered_pose_gap(status,1280*ms,now,'same',old,new,age,120*ms)
    assert not recovered_pose_gap(status,1290*ms+1,now,'same',old,new,age,120*ms)
    assert not recovered_pose_gap(status,1280*ms,now,'reset',old,new,age,120*ms)
    assert not recovered_pose_gap(dict(status,source_ns=old),1280*ms,now,'same',old,old,age,120*ms)
    assert not recovered_pose_gap(dict(status,source_ns=1200*ms),1280*ms,now,'same',old,1200*ms,age,120*ms)
    assert not recovered_pose_gap(dict(status,horizontal_valid=False),1280*ms,now,'same',old,new,age,120*ms)


@pytest.mark.parametrize('recovered', (True, False))
def test_720p_native_pilot_sends_neutral_then_resumes_only_on_new_valid_feedback(recovered):
    pytest.importorskip('rclpy')
    pytest.importorskip('stonefish_control.controllers.position_controller')
    from hold_smoke_pilot import HoldSmoke, time
    from station_hold import JoystickSample, StationHold

    ms = 1_000_000
    old,tick,new = (n*ms for n in (1000,1260,1100))
    old_status=dict(source_ns=old,source_clock_ns=1250*ms,feedback_source='svin2',truth_comparison=False,
                    clock_map_id='same',reason='selected_source_admitted',horizontal_valid=True,time_status='valid')
    traces,commands,applied,failures,resets = [],[],[],[],[]
    pilot=SimpleNamespace(
        args=SimpleNamespace(feedback_source='svin2'), started=700*ms, smoke_started=900*ms, finished=None,
        exit_code=None,
        bad_clock=False, wall_tick=time.monotonic(), tick=tick, prev=tick-20*ms, pressure=(1250*ms,2.5,time.monotonic()),
        admitted=lambda:None, health={old:old_status}, pose_gap_tick=None, pair_neutral_tick=None,
        demo_pose_gap_neutral=True, demo_pair_neutral=False, contact=None, last_admitted_epoch='same',
        last_admitted_pose=old, brief_pose_gap=brief_pose_gap, recovered_pose_gap=recovered_pose_gap,
        hold=StationHold(), hold_since=1200*ms, velocity=SimpleNamespace(reset=lambda:resets.append(True)),
        loss_count=0, recovery_count=0, paused_ns=0, z_integral=1., z_ff=-2., joys=OrderedDict(),
        joy=None, pending_release=None, drive_variable_current=lambda:True, in_open_b0=lambda *_:True,
        send=lambda **wrench:commands.append(wrench), report=lambda e,**row:traces.append((e,row)),
        fail=lambda e,**row:failures.append((e,row)), apply=lambda *row:applied.append(row),
    )
    pilot.emit_joy=lambda _:pilot.joys.update({pilot.tick:JoystickSample(pilot.tick,(0.,)*4)})
    HoldSmoke.step(pilot)
    assert commands == [{'fz':-2.}] and traces[0][0]=='pose_gap_neutral'
    assert traces[0][1]['wrench_frd']==(0.,0.,-2.,0.)
    assert pilot.loss_count==1 and pilot.hold_since is None and resets==[True]
    assert not applied and not failures

    pilot.tick += 20*ms
    if recovered:
        pilot.health[new] = dict(old_status, source_ns=new, source_clock_ns=pilot.tick)
        pilot.admitted = lambda:((0.,0.,2.5,0.,0.,0.),(0.,)*6,new)
    HoldSmoke.step(pilot)
    if recovered:
        assert traces[1][0]=='pose_gap_recovered' and traces[1][1]['pause_ns']==20*ms
        assert pilot.recovery_count==1 and pilot.paused_ns==20*ms and pilot.pose_gap_tick is None
        assert len(applied)==1 and not failures
    else:
        assert failures[0][0]=='pose_gap_neutral_not_recovered'
        assert not applied and pilot.recovery_count==0


@pytest.mark.parametrize('solver', ['', '<solver><erp value=".2"/></solver>'])
def test_physics_workers_are_an_isolated_stonefish_solver_option(tmp_path, solver):
    world = tmp_path/'world.scn'
    world.write_text(f'<scenario>{solver}<environment><ocean waves="unchanged"/>'
                     '</environment></scenario>')
    limit_physics_workers(world, 4)
    root = ET.parse(world).getroot()
    assert root.find('solver/multithreading').attrib == {'max_physics_threads': '4'}
    assert root.find('environment/ocean').attrib == {'waves': 'unchanged'}
    if solver:
        assert root.find('solver/erp').attrib == {'value': '.2'}
