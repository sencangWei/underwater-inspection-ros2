from dataclasses import replace
import json
from math import pi
from pathlib import Path
import sys

import numpy as np
from pytest import approx, raises
from scipy.spatial.transform import Rotation

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from audit_hold_dob_shadow import (EPOCH, MARKER, ending_interval_mean, evaluate, interval_mean,
                                   is_native_tick, project_force, window_bounds)
from audit_hold_smoke_truth import Odom
from horizontal_dob import HorizontalDOBConfig, HorizontalMotion


MS = 1_000_000
S = 1_000_000_000
O = Odom(('world_ned','bluerov2/odometry'),(0.,0.,2.5),(0.,0.,0.,1.),(0.,0.,0.))
CFG = HorizontalDOBConfig((70.,60.),(1.,10.),(8.,4.),1.,15.,250*MS,5*MS,40*MS)


def test_trapezoid_uses_brackets_without_extrapolating():
    times = [S,S+10*MS,S+20*MS]
    points = {t:np.asarray(x) for t,x in zip(times,((0.,0.),(10.,0.),(20.,0.)))}
    force, issue = interval_mean(S+3*MS,S+14*MS,times,points)
    assert force == approx((8.5,0.)) and issue is None
    assert interval_mean(S-1,S+14*MS,times,points) == (None,'unbracketed_thrust')
    del points[times[1]]
    assert interval_mean(S+3*MS,S+14*MS,times,points) == (None,'conflict_or_missing_yaw')
    assert interval_mean(S+3*MS,S+14*MS,[S,S+30*MS],{S:points[S],S+30*MS:points[S]}) == (
        None,'thrust_sampling_gap')


def test_projection_follows_short_yaw_arc_and_requires_truth_bracket():
    a,b = S,S+20*MS
    motion = {a:HorizontalMotion(a,EPOCH,(0.,0.),pi-.05),b:HorizontalMotion(b,EPOCH,(0.,0.),-pi+.05)}
    assert project_force(S+10*MS,(1.,0.,0.),motion,[a,b]) == approx((-1.,0.),abs=1e-9)
    assert project_force(S-1,(1.,0.,0.),motion,[a,b]) is None


def test_rotated_measured_force_gives_east_residual_but_no_estimate_by_default():
    stamps = range(S,S+100*MS,10*MS)
    o = replace(O,orientation=tuple(Rotation.from_euler('z',pi/2).as_quat()))
    truth = [(t,o) for t in stamps]
    thrust = [(t,(-4.,0.,0.,0.,0.,0.,0.,0.)) for t in stamps]
    axes = np.zeros((8,3))
    axes[0,0]=1
    coverage = evaluate(truth,thrust,axes,(stamps[0],stamps[-1]),CFG)
    assert coverage['interval_coverage_fraction'] == 1.
    assert coverage['legacy_debug_updates'] == 0
    replay = evaluate(truth,thrust,axes,(stamps[0],stamps[-1]),CFG,True)
    assert replay['legacy_debug_residual_ne_n']['east']['median'] == approx(4.)
    assert replay['legacy_debug_updates'] == 9


def test_conflict_at_a_single_timestamp_is_not_erased_or_bridged():
    times = range(S,S+50*MS,10*MS)
    force = (0.,)*8
    truth = [(t,O) for t in times]
    thrust = [(t,force) for t in times]+[(times[2],(1.,)*8)]
    report = evaluate(truth,thrust,np.zeros((8,3)),(times[0],times[-1]),CFG)
    assert report['window_force_conflicts'] == 1
    assert report['interval_bracket_status'] == {'usable_header_bracket': 2,'conflict_or_missing_yaw':2}
    assert report['interval_coverage_fraction'] == .5


def test_native_completed_step_uses_end_force_and_never_interpolates_missing_ticks():
    a,b,c = S,S+10*MS,S+20*MS
    force = {a:np.array((1.,0.)),b:np.array((10.,0.)),c:np.array((20.,0.))}
    assert ending_interval_mean(a,b,force) == ((10.,0.),None)
    assert ending_interval_mean(a,c,force) == ((15.,0.),None)
    assert ending_interval_mean(a,b+1,force) == (None,'odometry_not_on_native_tick_span')
    del force[b]
    assert ending_interval_mean(a,c,force) == (None,'missing_exact_applied_step_or_conflict')
    axes = np.zeros((8,3))
    axes[0,0] = 1
    report = evaluate([(a,O),(b,O)],[(b,(-3.,0.,0.,0.,0.,0.,0.,0.))],axes,(a,b),CFG,native_tick=True)
    assert report['native_tick_updates'] == 1
    assert report['native_tick_residual_ne_n']['north']['median'] == approx(3.)


def test_failed_run_task_can_supply_motion_but_cannot_supply_missing_hold():
    pilot = [dict(event='run_started',source_ns=S,feedback_source='truth'),
             dict(event='task_started',source_ns=2*S,feedback_source='truth'),
             dict(event='run_failed',source_ns=5*S,feedback_source='truth')]
    assert window_bounds(pilot,'hold',None) is None
    assert window_bounds(pilot,'task',None)==(2*S,5*S)
    assert window_bounds(pilot,'task',2.)==(2*S,4*S)


def test_exact_tick_requires_archived_probe_configuration_manifest_and_marker(tmp_path):
    snapshot = tmp_path/'config_snapshot'
    snapshot.mkdir()
    render, provenance = snapshot/'render_lane.json', snapshot/'thrust_clock_provenance.json'
    render.write_text('{}')
    assert not is_native_tick(tmp_path)
    render.write_text('{"thrust_clock_probe": true}')
    provenance.write_text(json.dumps({**dict.fromkeys(
        ('library_sha256','baseline_library_sha256','probe_source_sha256'),'0'*64), 'runtime_marker': MARKER}))
    log = tmp_path/'run.log'
    log.write_text('some output')
    with raises(ValueError,match='unproven native thrust'):
        is_native_tick(tmp_path)
    log.write_text(MARKER+'\n')
    assert is_native_tick(tmp_path)
