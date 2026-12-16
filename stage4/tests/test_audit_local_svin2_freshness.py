import struct
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from audit_local_svin2_freshness import CAMERAS, CLOCK, MS, pair_errors, score
from run_local_svin2_freshness import cdr_stamp

SOURCE = 1100*MS
WALL = 123_000*MS


def sent(source_ms, receipt_ms):
    return dict(source_ns=SOURCE+source_ms*MS, schedule_src_ns=SOURCE+receipt_ms*MS,
                wall_ns=WALL+receipt_ms*MS)


def status(sample, observed, *, valid, update):
    return dict(source_ns=SOURCE+sample*MS, source_clock_ns=SOURCE+observed*MS,
                publish_monotonic_ns=WALL+observed*MS, horizontal_valid=valid,
                odometry_published=update, feedback_source='svin2', truth_comparison=False,
                reason='selected_source_admitted' if valid else 'stale_source_stamp')


def example():
    return dict(
        first_source_ns=SOURCE, score_start_ns=SOURCE, last_source_ns=SOURCE+450*MS,
        wall_start_ns=WALL, input_counts={},
        inputs={CLOCK:[sent(t,t) for t in range(0,451,10)],
                CAMERAS[0]:[sent(0,20),sent(100,120),sent(200,220)],
                CAMERAS[1]:[sent(0,30),sent(100,130),sent(200,230)]},
        events=dict(
            native=[dict(source_ns=SOURCE,recv_wall_ns=WALL+109*MS),
                    dict(source_ns=SOURCE+100*MS,recv_wall_ns=WALL+390*MS)],
            admitted=[dict(source_ns=SOURCE,recv_wall_ns=WALL+110*MS)],
            status=[status(0,110,valid=True,update=True),
                    status(100,390,valid=False,update=False)]))


def test_age_reports_distinct_clock_wall_and_admission_metrics():
    admitted, report = score(example())
    assert set(admitted) == {SOURCE}
    assert report['native_pose_over_250']==1
    assert report['admitted_pose_over_250']==0
    assert report['native_pose_age_ms']['maximum']==290
    assert report['native_arrival_from_pair_dispatch_wall_ms']['maximum']==260
    assert report['controller_age_over_250_grid_samples']==19
    assert report['controller_valid_grid_samples_100hz']==15
    assert report['controller_grid_samples_100hz']==45


def test_raises_on_truth_feedback_or_out_of_window_admission():
    trial = example()
    trial['events']['status'][1]['odometry_published'] = True
    with pytest.raises(ValueError, match='out-of-window'):
        score(trial)
    trial['events']['status'][1]['truth_comparison'] = True
    with pytest.raises(ValueError, match='non-SVIn2'):
        score(trial)


def test_same_stamp_accuracy_ignores_nonshared_estimates():
    def pose(t,p,truth=False):
        return dict(source_ns=t,frame='world_ned' if truth else 'local_ned',
                    child='bluerov2/base_link',quaternion=(0,0,0,1),position=p)
    truth = [pose(SOURCE+(k*10)*MS,(k,0,0),True) for k in range(3)]
    t1, t2 = SOURCE+10*MS, SOURCE+20*MS
    a = {SOURCE:pose(SOURCE,(20,20,0)), t1:pose(t1,(21,20,0)), t2:pose(t2,(22,20,0))}
    b = {SOURCE:pose(SOURCE,(40,20,0)), t2:pose(t2,(42,20,0))}
    result = pair_errors([a,b],truth)
    assert result['exact_common_with_truth_count']==2
    assert result['by_arm'][0]['horizontal_rmse_m']==0
    assert result['by_arm'][1]['horizontal_rmse_m']==0


def test_serialized_stamps_are_not_modified():
    payload = b'\0\1\0\0'+struct.pack('<iI',1,100*MS)+b'payload'
    assert cdr_stamp(payload)==SOURCE
