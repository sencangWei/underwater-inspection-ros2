from dataclasses import replace
from pathlib import Path
import sys

import numpy as np
import pytest

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from online_plan_handoff import (LOCAL_FRAMES, MAX_POSE_AGE_NS, LivePose, MapKey,
                                 admit_route, request_from_live_pose)
from volume_planner import CertifiedSpace, FREE, UNKNOWN, Volume


NOW = 10_000_000_000
MAX_MAP_AGE = 1_500_000_000  # Fixture value, not a deployment threshold.
MAP = MapKey(NOW-800_000_000,'stage3_map','epoch-a','revision-a')
START = (1.625,2.125,2.125)
GOAL = (4.625,2.125,2.125)


def pose(position=START, *, stamp=NOW-100_000_000, **changes):
    status = dict(feedback_source='svin2',truth_comparison=False,time_status='valid',
                  horizontal_valid=True,full_state_valid=True,reason='selected_source_admitted',
                  frame_id=LOCAL_FRAMES[0],child_frame_id=LOCAL_FRAMES[1],
                  clock_map_id='epoch-a',source_ns=stamp,sample_time_session_ns=stamp)
    return LivePose(stamp,LOCAL_FRAMES,position,dict(status,**changes))


def certificate(*, block=None):
    voxels = np.full((25,25,25),FREE)
    if block is not None:
        voxels[block] = UNKNOWN
    return CertifiedSpace(Volume(voxels,(0.,0.,0.),.25,'local_ned'),.55)


def evaluate(path=(START,GOAL), *, latest_map=MAP, latest_pose=None, now=NOW,
             cert=None, backdate_request=False):
    request_at = NOW-100_000_000 if backdate_request else NOW
    request = request_from_live_pose(request_at,MAP,pose(),max_map_age_ns=MAX_MAP_AGE)
    assert request is not None
    latest_pose = pose() if latest_pose is None else latest_pose
    return admit_route(now,request,path,latest_map,latest_pose,max_map_age_ns=MAX_MAP_AGE,
                       max_join_m=.20,edge_free=(cert or certificate()).edge_free)


def test_snapshots_use_exact_pose_and_recheck_safe_small_join():
    request = request_from_live_pose(NOW,MAP,pose(),max_map_age_ns=MAX_MAP_AGE)
    assert request.start_ned_m == START and request.pose_source_ns == pose().source_ns
    assert request.map_key == MAP
    assert evaluate().path_ned_m == (START,GOAL)
    moved = (1.725,2.125,2.125)
    result = evaluate(latest_pose=pose(moved,stamp=NOW-50_000_000),backdate_request=True)
    assert result.reason == 'admitted' and result.path_ned_m == (moved,START,GOAL)


def test_b1_fiducial_pair_requires_explicit_scope_and_never_accepts_truth(monkeypatch):
    args = dict(max_map_age_ns=MAX_MAP_AGE)
    estimate = pose(feedback_source='fusion')
    monkeypatch.delenv('STAGE3_B1_FIDUCIAL_AID',raising=False)
    assert request_from_live_pose(NOW,MAP,estimate,**args) is None
    monkeypatch.setenv('STAGE3_B1_FIDUCIAL_AID','1')
    assert request_from_live_pose(NOW,MAP,estimate,**args) is not None
    assert request_from_live_pose(NOW,MAP,pose(),**args) is None
    assert request_from_live_pose(NOW,MAP,pose(feedback_source='fusion',truth_comparison=True),**args) is None


@pytest.mark.parametrize(('kwargs','reason'),[
    ({'path':()},'no_route'),
    ({'path':(START,)},'malformed_path'),
    ({'path':(START,START,GOAL)},'malformed_path'),
    ({'path':(START,(float('nan'),0.,0.))},'malformed_path'),
    ({'path':((.85,-.15,3.25),GOAL)},'wrong_request_start'),
    ({'latest_map':replace(MAP,revision='changed payload or TF')},'request_superseded'),
    ({'latest_map':replace(MAP,frame_id='world_ned')},'map_missing_stale_or_unbound'),
    ({'latest_map':replace(MAP,source_ns=NOW-MAX_MAP_AGE-1)},'map_missing_stale_or_unbound'),
    ({'latest_map':replace(MAP,source_ns=NOW+1)},'map_missing_stale_or_unbound'),
    ({'latest_pose':pose(stamp=NOW-MAX_POSE_AGE_NS-1)},'pose_missing_or_stale'),
    ({'latest_pose':pose(stamp=NOW+1)},'pose_missing_or_stale'),
    ({'latest_pose':pose(clock_map_id='epoch-b')},'map_pose_epoch_mismatch'),
    ({'latest_pose':pose(feedback_source='truth',truth_comparison=True)},'pose_not_exact_admitted_state'),
    ({'latest_pose':pose(full_state_valid=False)},'pose_not_exact_admitted_state'),
    ({'latest_pose':pose(horizontal_valid=False)},'pose_not_exact_admitted_state'),
    ({'latest_pose':pose(sample_time_session_ns=NOW-1)},'pose_not_exact_admitted_state'),
    ({'latest_pose':pose(source_ns=NOW-1)},'pose_not_exact_admitted_state'),
    ({'latest_pose':pose(frame_id='stage3_odom')},'pose_not_exact_admitted_state'),
    ({'latest_pose':pose(stamp=NOW-120_000_000)},'request_superseded'),
    ({'latest_pose':pose((1.9,2.125,2.125))},'current_pose_too_far_from_start'),
])
def test_stop_has_no_path(kwargs, reason):
    result = evaluate(**kwargs)
    assert result.reason == reason and result.path_ned_m == ()


def test_unknown_along_chord_rejects_despite_safe_endpoints():
    cert = certificate(block=(12,8,8))
    assert cert.contains(START) and cert.contains(GOAL)
    assert evaluate(cert=cert).reason == 'uncertified_segment'


def test_current_pose_join_and_certificate_errors_are_fail_closed():
    request = request_from_live_pose(NOW,MAP,pose(),max_map_age_ns=MAX_MAP_AGE)
    moved = pose((1.525,2.125,2.125))

    def check(a, b):
        return a != moved.position_ned_m

    def raise_error(a, b):
        raise ValueError('alignment not certified')

    opts = dict(max_map_age_ns=MAX_MAP_AGE,max_join_m=.20)
    assert admit_route(NOW,request,(START,GOAL),MAP,moved,edge_free=check,**opts).reason == 'uncertified_segment'
    assert admit_route(NOW,request,(START,GOAL),MAP,moved,edge_free=raise_error,**opts).reason == 'certificate_unavailable'
