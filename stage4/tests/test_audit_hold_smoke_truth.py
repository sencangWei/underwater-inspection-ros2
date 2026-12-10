from dataclasses import replace
from pathlib import Path
import sys

import pytest

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
import audit_hold_smoke_truth as audit


S = 1_000_000_000
MS = 1_000_000
X = audit.Odom(audit.LOCAL_FRAMES,(.3,-.2,2.5),(0.,0.,0.,1.),(.2,0.,0.))
N = replace(X,frames=('world','world'),position=(.1,.2,.3))


def isolation_inputs():
    t = 6*S
    status = dict(feedback_source='svin2',truth_comparison=False,time_status='valid',horizontal_valid=True,
                  reason='selected_source_admitted',frame_id='local_ned',child_frame_id='bluerov2/base_link',
                  clock_map_id='epoch',covariance_source='covariance',source_ns=t,sample_time_session_ns=t)
    rows = [dict(feedback_source='svin2',reason='locked_on_release',source_ns=t+20*MS,
                 pose_stamp_ns=t,feedback_epoch='epoch',ne_m=[.3,-.2],velocity_ne_mps=[.2,0.],
                 lock_pose_bracket_ns=[t,t],lock_stamp_ns=t,lock_ne_m=[.3,-.2])]
    streams = {audit.NATIVE:[(t,N)], audit.ADMITTED:[(t,X)], audit.ADMITTED_STATUS:[status],
               audit.NATIVE_STATUS:[dict(source_ns=t,horizontal_valid=True)]}
    config = [dict(event='configured',feedback_source='svin2',truth_comparison=False,
                   odom_input=audit.NATIVE,status_input=audit.NATIVE_STATUS,require_source_status=True)]

    def endpoints(pub,sub):
        return {'publishers':[dict(node=pub)],'subscribers':[dict(node=x) for x in sub]}

    graph = {audit.TRUTH:endpoints('stonefish_simulator',[audit.RECORDER]),
             audit.NATIVE:endpoints('okvis_node',[audit.ROUTER]),
             audit.ADMITTED:endpoints(audit.ROUTER,[audit.PILOT]),
             audit.ADMITTED_STATUS:endpoints(audit.ROUTER,[audit.PILOT])}
    return rows,streams,config,graph


def test_source_checks_routed_values_and_graph():
    rows,streams,config,graph = isolation_inputs()
    result = audit.prove_controller_source(rows,streams,config,graph)
    assert result['passed']
    assert result['exact_native_pose_stamps']==1
    rows[0]['ne_m']=[.31,-.2]
    assert 'controller_values_differ_from_admitted_odometry' in audit.prove_controller_source(
        rows,streams,config,graph)['failures']


def test_rejects_truth_subscriber_even_when_estimator_messages_match():
    rows,streams,config,graph = isolation_inputs()
    graph[audit.TRUTH]['subscribers'].append(dict(node=audit.PILOT))
    result = audit.prove_controller_source(rows,streams,config,graph)
    assert not result['passed']
    assert not result['graph_checks']['truth_recorder_only']


def test_rejects_release_bracket_from_wrong_epoch():
    rows,streams,config,graph = isolation_inputs()
    t = rows[0]['pose_stamp_ns']
    lo = t-30*MS
    rows[0].update(lock_pose_bracket_ns=[lo,t],lock_stamp_ns=t-15*MS)
    streams[audit.ADMITTED].append((lo,X))
    streams[audit.NATIVE].append((lo,N))
    streams[audit.NATIVE_STATUS].append(dict(source_ns=lo,horizontal_valid=True))
    streams[audit.ADMITTED_STATUS].append(dict(streams[audit.ADMITTED_STATUS][0],source_ns=lo,
         sample_time_session_ns=lo,clock_map_id='unrelated'))
    assert 'release_bracket_not_admitted_svin2' in audit.prove_controller_source(
        rows,streams,config,graph)['failures']


def test_rejects_local_pose_substituted_under_matching_native_stamp():
    rows,streams,config,graph = isolation_inputs()
    t = rows[0]['pose_stamp_ns']+1
    rows.append(dict(rows[0],reason='braking',source_ns=t+20*MS,pose_stamp_ns=t,ne_m=[.45,-.2]))
    streams[audit.ADMITTED].append((t,replace(X,position=(.45,-.2,2.5))))
    streams[audit.NATIVE].append((t,N))
    streams[audit.NATIVE_STATUS].append(dict(source_ns=t,horizontal_valid=True))
    streams[audit.ADMITTED_STATUS].append(dict(streams[audit.ADMITTED_STATUS][0],source_ns=t,sample_time_session_ns=t))
    assert 'routed_state_not_rigid_native_conversion' in audit.prove_controller_source(
        rows,streams,config,graph)['failures']


def motion_inputs():
    start = 5*S
    release = start+5*MS
    returned = start+S
    holding = start+2*S

    def distance(t):
        sec=(t-start)/S
        return sec*.2 if sec<=1 else max(.04,.2-.16*(sec-1))

    truth = [(t,replace(X,frames=('world_ned','bluerov2/odometry'),position=(30.+distance(t),20.,2.5)))
             for t in range(start-10*MS,holding+10*S+21*MS,10*MS)]
    joy = [(start-5*MS,(1.,0.,0.,0.)),(release,(0.,0.,0.,0.))]
    rows = [dict(reason='locked_on_release',lock_stamp_ns=release,source_ns=start+20*MS,mode='brake'),
            dict(mode='return',source_ns=returned)]
    rows += [dict(mode='hold',source_ns=t,translation_permitted=True,lock_stamp_ns=release)
             for t in range(holding,holding+10*S+20*MS,20*MS)]
    return rows,truth,joy


def test_physical_error_is_relative_to_actual_interpolated_joy_release():
    result = audit.physical_metrics(*motion_inputs())
    assert result['joy_release_matches_lock']
    assert result['complete_hold_window']
    assert result['actual_horizontal_speed_at_release_mps']==pytest.approx(.2)
    assert result['max_horizontal_overshoot_before_return_m']==pytest.approx(.199)
    assert result['max_hold_horizontal_error_m']==pytest.approx(.039)
    assert result['final_hold_horizontal_error_m']==pytest.approx(.039)


def test_missing_locked_joy_or_truth_gap_cannot_count_physical_pass():
    rows,truth,joy = motion_inputs()
    assert not audit.physical_metrics(rows,truth,joy[:1])['joy_release_matches_lock']
    with pytest.raises(ValueError,match='gap in simulator truth'):
        audit.physical_metrics(rows,[x for x in truth if not 11*S <= x[0] < 11*S+60*MS],joy)
    result = audit.physical_metrics(rows[:-2],truth,joy)
    assert not result['complete_hold_window']
    assert result['final_hold_horizontal_error_m'] is None


def test_offline_audit_does_not_confuse_provisional_brake_with_latch():
    rows,truth,joy = motion_inputs()
    edge = joy[-1][0]
    rows.insert(0,dict(source_ns=edge+MS,mode='brake',reason='awaiting_release_pose',
                       joy_stamp_ns=edge))
    result = audit.physical_metrics(rows,truth,joy)
    assert result['brake_source_ns']==edge+MS
    assert result['lock_latch_source_ns']==rows[1]['source_ns']
    assert result['joy_release_matches_lock']
