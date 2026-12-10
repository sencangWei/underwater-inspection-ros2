import json
import math
from pathlib import Path
import sys
from types import SimpleNamespace

import pytest

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from live_demo_monitor import (NS, DemoClock, HoldStatus, JsonTail, KnownPipeStatus, Stream, atomic_write,
                               grid_projection, imu_values, query_status, source_value, terminal_line)


def test_clock_reports_measured_pace_and_paused_clock_cannot_keep_it_fresh():
    clock = DemoClock()
    assert clock.status(NS,2)['state']=='no_messages'
    clock.observe(NS, NS)
    clock.observe(16*NS//10, 2*NS)
    assert clock.status(2*NS,2)['sim_s_per_wall_s'] == .6
    clock.observe(16*NS//10, 4*NS)
    assert clock.status(5*NS,2)['state'] == 'stale'
    assert clock.status(5*NS,2)['sim_s_per_wall_s'] is None
    clock.observe(NS, 6*NS)
    assert clock.status(6*NS,2)['sim_s_per_wall_s'] is None


def test_imu_shows_attitude_only_when_orientation_is_reported():
    gyro = SimpleNamespace(x=.1,y=.2,z=.3)
    imu = SimpleNamespace(angular_velocity=gyro,linear_acceleration=gyro,
                          orientation=SimpleNamespace(x=0,y=0,z=math.sqrt(.5),w=math.sqrt(.5)),
                          orientation_covariance=[0]*9)
    assert imu_values(imu)['orientation_rpy_deg'] == pytest.approx([0.,0.,90.])
    imu.orientation_covariance[0] = -1
    assert imu_values(imu)['orientation_rpy_deg'] is None
    assert imu_values(imu)['gyro_rad_s'] == [.1,.2,.3]


def test_waiting_stale_future_and_unique_receipt_spacing():
    stream = Stream()
    assert stream.status(NS, NS, 1) == {'state':'no_messages'}
    stream.observe(NS,NS,{})
    stream.observe(NS,NS+NS//4,{})
    stream.observe(NS+NS//2,NS+NS//2,{})
    assert stream.status(2*NS,NS*2,1)['unique_receipt_hz'] == 2
    assert stream.status(2*NS,NS,1)['state'] == 'ahead_of_last_clock'
    assert stream.status(3*NS,NS,1)['state'] == 'stale'
    stream.observe(NS//2,4*NS,{})
    assert stream.status(4*NS,NS//2,1)['unique_receipt_hz'] is None


def test_unstamped_current_is_not_assigned_a_fake_age():
    stream = Stream()
    stream.observe(None,NS,{'applied_ned_m_s':[0,.3,0]})
    status = stream.status(NS,5*NS,2)
    assert status['source_ns'] is None and status['source_age_ms'] is None
    assert status['state'] == 'receiving'
    assert source_value(False) is None


def row(ns, mode='hold', lock=NS, offset=.1):
    return dict(event='hold_sample',source_ns=ns,mode=mode,translation_permitted=True,feedback_source='svin2',
                feedback_epoch='real_estimate_epoch',lock_stamp_ns=lock,pose_stamp_ns=ns,
                ne_m=[offset,0.],lock_ne_m=[0.,0.])


def test_hold_metrics_are_only_for_a_contiguous_lock_after_true_hold_state():
    m = HoldStatus()
    m.on_row(row(NS,mode='return',offset=3.),NS)
    for i in range(60):
        t = NS + (i+1)*NS//5
        m.on_row(row(t,offset=.2 if i==4 else .1),t)
    values = m.latest.values
    assert values['hold_peak_offset_m'] == .2
    assert values['control_pose_age_ms'] == 0.
    assert values['first_sample_at_or_after_10s'] == {'elapsed_s':10.,'error_m':.1}
    assert 'not independent localization accuracy' in values['error_scope']
    trace = m.status(13*NS,13*NS,2)['error_trace']
    assert trace[0] == [0.,.1] and [10.,.1] in trace
    m.on_row(dict(event='run_failed',source_ns=14*NS,reason='stale_sensor'),14*NS)
    assert m.latest.values['event'] == 'run_failed'
    assert m.latest.values['reason'] == 'stale_sensor'
    assert m.latest.values['control_pose_age_ms'] == 0.
    assert m.status(14*NS,14*NS,2)['error_trace'] == trace


def test_loss_of_hold_gap_or_new_lock_cannot_extend_previous_window():
    m = HoldStatus()
    m.on_row(row(NS,offset=.5),NS)
    m.on_row(row(NS+NS//5,mode='brake'),NS)
    assert m.latest.values['hold_peak_offset_m'] is None
    t = 14*NS
    m.on_row(row(t),t)
    assert m.latest.values['hold_elapsed_s'] == 0
    assert m.latest.values['first_sample_at_or_after_10s'] is None
    m.on_row(row(t+NS//5,lock=2*NS),t+NS//5)
    assert m.latest.values['hold_elapsed_s'] == 0


def test_completed_trace_does_not_leak_into_a_new_holding_episode_with_same_lock():
    h = HoldStatus()
    t = NS
    for i in range(57):
        t = NS + i*NS//5
        h.on_row(row(t,offset=.1),t)
    h.on_row(row(t+NS//5,mode='brake'),t+NS//5)
    assert h.latest.values['first_sample_at_or_after_10s'] is not None
    t += 2*NS//5
    h.on_row(row(t,offset=.3),t)
    assert h.status(t,t,2)['error_trace'] == [[0.,.3]]
    assert h.latest.values['first_sample_at_or_after_10s'] is None


@pytest.mark.parametrize('decision',['STOP','PATH'])
def test_known_live_query_is_never_labelled_as_tracking(decision):
    event = dict(kind='live_map_query',published_commands=False,three_d={'result':decision},
                 fixed_depth={'result':'STOP'},path_local_ned_m=[] if decision=='STOP' else [[1,2,3]])
    data = query_status(event)
    assert data['result'] == decision
    assert data['execution'] == 'read_only_query_never_commands'
    assert query_status({**event,'published_commands':True}) is None
    assert query_status({}) is None


def test_certified_native_planned_result_is_displayed_without_following():
    event = dict(kind='live_map_query', published_commands=False,
                 three_d={'result':'planned', 'all_segments_certified':True},
                 fixed_depth={'result':'STOP'}, path_local_ned_m=[[0.,0.,2.5], [1.,0.,3.5]])
    observed = query_status(event)
    assert observed['result'] == 'PATH' and observed['waypoint_count'] == 2
    assert observed['execution'] == 'read_only_query_never_commands'
    assert observed['certified_path_north_depth_m'] == [[0.,2.5],[1.,3.5]]
    assert query_status(dict(event, three_d={'result':'planned'})) is None
    assert query_status(dict(event, path_local_ned_m=[[0.,0.,2.5],[float('nan'),0.,3.5]]))[
        'certified_path_north_depth_m'] is None


def test_live_query_distinguishes_estimated_start_and_not_admitted_from_stop():
    event = dict(kind='live_map_query',published_commands=False,three_d={'result':'STOP'},
                 query_start_source='exact_admitted_svin2')
    assert query_status(event)['start_source']=='exact_admitted_svin2'
    rejected = dict(kind='live_map_query_rejected',published_commands=False,reason='map_to_odom_changed_since_snapshot')
    value = query_status(rejected)
    assert value['result']=='REJECTED' and value['reason']==rejected['reason']
    assert query_status(dict(rejected,published_commands=True)) is None


def test_grid_downsampling_preserves_block_occupancy_and_unknown():
    cells = [0,-1,0,100, 0,0,-1,0,
             0,0,0,12, 0,0,0,0]
    p = grid_projection(cells,4,4,.1,'map',limit=2)
    assert (p['width'],p['height'],p['stride']) == (2,2,2)
    assert p['cells'] == [-1,100,0,-1]
    assert 'not the 3D planning map' in p['scope']


def test_grid_rectangular_edge_and_malformed_input():
    assert grid_projection([0,-1,100,0,0,0],3,2,.1,'map',limit=2)['cells'] == [-1,100]
    assert grid_projection([],3,2,.1,'map')['valid'] is False
    assert grid_projection([0],1,1,float('nan'),'map')['valid'] is False
    assert grid_projection([0],1,1,.1,'map')['cells'] == [0]


def test_tail_retries_partial_line_and_handles_file_replacement(tmp_path):
    p = tmp_path/'pilot.jsonl'
    tail = JsonTail(p)
    assert list(tail.read()) == []
    p.write_text('{"a":1}\n{"b":')
    assert list(tail.read()) == [{'a':1}]
    with p.open('a') as f:
        f.write('2}\n')
    assert list(tail.read()) == [{'b':2}]
    p2 = tmp_path/'replacement'
    p2.write_text('{"c":3}\n')
    p2.replace(p)
    assert list(tail.read()) == [{'c':3}]


def test_atomic_snapshot(tmp_path):
    p = tmp_path/'status.json'
    atomic_write(p,'{"state":"waiting"}')
    atomic_write(p,'{"state":"ready"}')
    assert json.loads(p.read_text()) == {'state':'ready'}
    assert list(tmp_path.iterdir()) == [p]


def test_terminal_shows_waiting_without_misrepresenting_it_as_stop():
    waiting = {'state':'no_messages'}
    streams = {k:waiting for k in ('left_camera','right_camera','imu','bar30','ping360','octomap','nav2_path','feedback')}
    txt = terminal_line({'streams':streams,'hold':waiting,'three_d_query':waiting})
    assert '声呐 待数据' in txt and '跟踪未核验' in txt
    assert 'STOP' not in txt


def test_known_pipe_only_accepts_valid_truth_tracking_and_keeps_plan_identity():
    pipe = KnownPipeStatus()
    row = dict(event='known_pipe_tracking',feedback_source='truth',plan_id='p01-a',source_ns=2*NS,
               actual_pose_source_ns=2*NS-20_000_000,target_ned_m=[1.,0.,3.],actual_ned_m=[.9,0.,2.8],
               goal_distance_m=.11)
    pipe.on_row({**row,'feedback_source':'svin2'},2*NS)
    pipe.on_row({**row,'actual_pose_source_ns':NS},2*NS)
    assert pipe.status(2*NS,2*NS,1)['state']=='no_messages'
    pipe.on_row(row,2*NS)
    pipe.on_row(dict(event='known_pipe_goal_reached',feedback_source='truth',plan_id='other',source_ns=2*NS),2*NS)
    got = pipe.status(2*NS,2*NS,1)
    assert got['values']['event']=='known_pipe_tracking'
    assert got['north_depth_trace']==[{'target_north_depth_m':[1.,3.],'actual_north_depth_m':[.9,2.8]}]
    pipe.on_row(dict(event='known_pipe_goal_reached',feedback_source='truth',plan_id='p01-a',source_ns=2*NS,
                     final_error_m=.09),2*NS)
    assert pipe.latest.values['event']=='known_pipe_goal_reached'
    assert pipe.latest.values['final_error_m']==.09
    assert 'truth control comparison' in got['scope']
