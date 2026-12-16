from array import array
from hashlib import sha256
from pathlib import Path
import sys
from types import SimpleNamespace

import pytest

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from onboard_runtime_probe import LOCAL_FRAMES, MAP_TOPIC, NS, Probe


def status(tick, **kwargs):
    return dict(dict(source_ns=tick,sample_time_session_ns=tick,clock_map_id='epoch',
                     frame_id=LOCAL_FRAMES[0],child_frame_id=LOCAL_FRAMES[1],feedback_source='svin2',
                     truth_comparison=False,horizontal_valid=True,full_state_valid=True,time_status='valid',
                     odometry_published=True,reason='selected_source_admitted'), **kwargs)


def octomap(tick, data):
    sec,nanosec = divmod(tick,NS)
    header = SimpleNamespace(stamp=SimpleNamespace(sec=sec,nanosec=nanosec),frame_id='stage3_map')
    return SimpleNamespace(header=header,data=array('b',data),id='ColorOcTree',binary=False,resolution=.1)


def test_pose_count_requires_exact_complete_pair_even_with_heartbeat_repeats():
    p = Probe('sim')
    p.odom(NS,LOCAL_FRAMES,3*NS,NS)
    p.status(status(NS, truth_comparison=True),3*NS,NS)
    p.status(status(NS+1),3*NS,NS+1)
    assert p.report(NS)['streams']['exact_pose']['messages'] == 0
    p.status(status(NS),3*NS+25_000_000,NS+50_000_000)
    p.odom(NS,LOCAL_FRAMES,4*NS,NS+NS//2)
    p.status(status(NS),4*NS,NS+NS//2)
    r = p.report(2*NS)
    assert r['streams']['exact_pose']['messages'] == 1
    assert r['counts']['exact_pose_fresh_at_probe'] == 1
    assert r['pose_status_receipt_skew_ms']['p95'] == 25
    assert r['streams']['exact_pose']['source_age_ms']['p95'] == 50


def test_stamped_map_duplicates_and_guidance_expiration_report_separately():
    p = Probe('sim')
    p.odom(2*NS,LOCAL_FRAMES,5*NS,2*NS)
    p.status(status(2*NS),5*NS,2*NS)
    first = octomap(NS,[1,2])
    p.map(first,5*NS,NS)
    p.map(octomap(2*NS,[1,2]),6*NS,2*NS)
    p.map(octomap(2*NS+1,[1,3]),7*NS,2*NS+1)
    p.map(octomap(3*NS,[1,2]),8*NS,3*NS)
    lease = dict(issued_ns=2*NS+50_000_000,pose_source_ns=2*NS,map_source_ns=NS,
                 clock_map_id='epoch',native_payload_sha256=sha256(first.data.tobytes()).hexdigest())
    p.guidance(lease,9*NS,2*NS+200_000_000)
    p.pilot({'event':'live_bay_tracking_stop','reason':'map_missing_stale_or_unbound'},9*NS,None)
    r = p.report(5*NS)
    assert r['streams'][MAP_TOPIC]['messages'] == 4
    assert r['streams']['map_content']['rate_over_run_hz'] == .4
    assert r['counts']['guidance_matched_at_probe'] == 1
    assert r['counts']['guidance_expired_at_probe'] == 1
    assert r['guidance_source_timing_ms']['pose']['p95'] == 50
    assert r['guidance_source_timing_ms']['remaining_lease']['p95'] == -30
    assert r['stop_reasons'] == {'map_missing_stale_or_unbound':1}


def test_map_rate_counts_only_native_full_color_octree():
    p = Probe('unverified')
    msg = octomap(NS,[1,2])
    msg.binary = True
    p.map(msg,3*NS,None)
    msg.binary, msg.id = False, 'OcTree'
    p.map(msg,4*NS,None)
    assert p.report(NS)['streams']['map_content']['messages'] == 0


def test_age_remains_unverified_without_a_current_clock():
    p = Probe('unverified')
    p.clock(NS,NS)
    p.clock(3*NS//2,2*NS)
    assert p.use_clock(2*NS,2*NS) is None
    assert p.report(2*NS)['sim_source_seconds_per_wall_second'] == pytest.approx(.5)
    p = Probe('sim')
    p.clock(NS,NS)
    assert p.use_clock(NS+50_000_000) == NS
    p.clock(NS,2*NS)
    assert p.use_clock(2*NS) is None
    assert Probe('ros-wall').use_clock(NS,2*NS) == 2*NS
