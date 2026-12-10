import json
from pathlib import Path
import sqlite3
import struct
import subprocess
import sys

import pytest

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
import audit_hold_latency as audit


NS, MS = audit.NS, audit.MS
BASE = 5 * NS
WALL = 1_799_999_999_900_000_000


def cdr(stamp, big=False):
    return (b'\0\0\0\0' if big else b'\0\1\0\0') + struct.pack(
        '>iI' if big else '<iI', *divmod(stamp,NS))


def write_rows(path, rows):
    path.write_text(''.join(json.dumps(row)+'\n' for row in rows))


def bag(path, streams):
    with sqlite3.connect(path) as db:
        db.executescript('CREATE TABLE topics(id INTEGER PRIMARY KEY,name TEXT);'
                         'CREATE TABLE messages(topic_id INTEGER,timestamp INTEGER,data BLOB);')
        for i,(name,rows) in enumerate(streams.items(),1):
            db.execute('INSERT INTO topics VALUES (?,?)',(i,name))
            db.executemany('INSERT INTO messages VALUES (?,?,?)',
                           ((i,wall,cdr(source)+b'image remainder') for source,wall in rows))


@pytest.fixture
def trial(tmp_path):
    raw = tmp_path/'raw'
    raw.mkdir()
    lo,hi = BASE,BASE+200*MS
    middle = BASE+75*MS
    last = BASE+150*MS
    clock = [(lo,WALL),(lo+50*MS,WALL+50*MS),(lo+100*MS,WALL+100*MS),
             (hi,WALL+200*MS),(BASE+400*MS,WALL+400*MS)]
    # Right arrives after left. One unpaired stamp must not enter any stage metric.
    bag(raw/'run_0.db3',{
        audit.CLOCK:clock[:3], audit.TOPICS['left']:[(middle,WALL+95*MS)],
        audit.TOPICS['right']:[(middle,WALL+105*MS)], audit.TOPICS['native']:[(middle,WALL+155*MS)],
        audit.TOPICS['feedback']:[(middle,WALL+172*MS)],
    })
    bag(raw/'run_1.db3',{
        audit.CLOCK:clock[3:], audit.TOPICS['left']:[(last,WALL+182*MS), (last,WALL+183*MS)],
        audit.TOPICS['right']:[(last-10*MS,WALL+190*MS)],
    })
    write_rows(tmp_path/'pilot.jsonl',[
        dict(event='run_started',source_ns=lo),
        dict(event='run_failed',source_ns=hi,reason='position_stale'),
    ])
    write_rows(tmp_path/'feedback.jsonl',[
        dict(event='snapshot',source_ns=middle,source_clock_ns=lo+172*MS,
             odometry_published=True),
        dict(event='snapshot',source_ns=lo-100*MS,source_clock_ns=lo+180*MS,
             reason='stale_source_stamp'),
    ])
    (tmp_path/'run.log').write_text(
        '[1799999999.998000000] STAGE1_STEREO snapshot=2 stamp_ns=5075000000 publish_us=425\n'
        'STAGE1_STEREO_ASYNC_TOTAL submitted=5 completed=4 not_ready=8\n')
    return tmp_path


def test_prefix_keeps_each_exact_join_and_split_receipt(trial):
    r = audit.audit(trial,label='test')
    assert r['label']=='test'
    assert r['bag_splits']==2
    assert r['window']['terminal']['reason']=='position_stale'
    assert r['clock']['mapped_sim_seconds_per_wall_second']==1.
    assert r['clock_to_pair']['p95_ms']==30.
    assert r['pair_to_native']['p95_ms']==50.
    assert r['native_to_feedback']['p95_ms']==17.
    assert r['clock_to_feedback']['p95_ms']==97.
    assert r['stereo_pairs']==1
    assert r['missing_left_partner']==r['missing_right_partner']==1
    assert r['topics']['left']['duplicates']==1
    assert r['stale_windows']==1
    assert r['router_stale_episodes'][0]['first_age_ms']==280.
    assert r['stereo_pub_callback_ms']['median_ms']==.425
    assert r['graphics']['stereo_async_camera_totals'][0]['not_ready']==8
    assert 'CPU or GPU' in r['timing_basis']


def test_window_respects_missing_task_and_complete_whole(trial):
    with pytest.raises(ValueError,match='no positive task window'):
        audit.audit(trial,phase='task')
    assert audit.audit(trial,phase='startup')['window_s']==.2
    write_rows(trial/'pilot.jsonl',[
        dict(event='run_started',source_ns=BASE),
        dict(event='task_started',source_ns=BASE+50*MS),
        dict(event='hold_sample',source_ns=BASE+100*MS,mode='hold',pose_stamp_ns=BASE+75*MS),
        dict(event='task_finished',source_ns=BASE+200*MS),
        dict(event='run_finished',source_ns=BASE+400*MS),
    ])
    r = audit.audit(trial,phase='hold')
    assert r['window_s']==.1
    assert r['window']['state_counts']=={'hold':1}
    assert r['control_feedback_source_age_ms']['median_ms']==25.
    assert audit.audit(trial,phase='whole')['wall_window_s']==.4
    assert audit.audit(trial,phase='task',seconds=.05)['window_s']==.05


def test_clock_mapping_never_extrapolates_and_checks_cdr():
    assert audit.source_stamp(cdr(BASE,big=True))==BASE
    with pytest.raises(ValueError,match='invalid ROS'):
        audit.source_stamp(b'\0\1\0\0'+struct.pack('<iI',0,NS))
    with pytest.raises(ValueError,match='CDR'):
        audit.source_stamp(b'short')
    assert audit.mapped_receipt({BASE:WALL, BASE+20:WALL+40}, [BASE-10,BASE+10,BASE+21])=={
        BASE+10:WALL+20}


def test_starvation_requires_consecutive_same_epoch_admissions():
    def admitted(stamp, output, epoch='a'):
        return dict(source_ns=stamp*MS,output_ns=output*MS,clock_map_id=epoch,
                    horizontal_valid=True,odometry_published=True)

    r = audit.admission_starvation([
        admitted(10,80), admitted(100,260), admitted(200,370),
        admitted(300,495,'b'), admitted(400,550,'b'),
        dict(admitted(500,590,'b'),output_ns=None), admitted(600,700,'b'),
        admitted(700,801,'b')])
    assert r['above_250_ms']==1  # Exactly 250 ms is admitted.
    assert r['admissions_missing_required_provenance']==1
    assert r['age_before_replacement_ms']['n']==4
    assert r['age_before_replacement_ms']['max_ms']==270.
    assert r['slowest_intervals'][0]['previous_source_ns']==100*MS


def test_gpu_phases_keep_stamps_eyes_and_detect_conflicts(trial):
    path = trial/'run.log'
    trace = []
    for snapshot,stamp in ((4,BASE+10*MS),(5,BASE+20*MS),(6,BASE+300*MS)):
        for eye,offset in (('left',0),('right',5)):
            for phase,ms in zip(audit.GPU_PHASES,(1,3,10,11)):
                trace.append(f'STAGE4_STEREO_GPU phase={phase} snapshot={snapshot} stamp_ns={stamp} '
                             f'wall_mono_ns={BASE+(ms+offset)*MS} eye={eye}')
    trace.append(f'STAGE4_STEREO_GPU phase=readback_done snapshot=5 stamp_ns={BASE+20*MS} '
                 f'wall_mono_ns={BASE+29*MS} eye=right')
    path.write_text('\n'.join(trace))
    got = audit.audit(trial)['graphics']['stereo_gpu_by_source_stamp']
    assert got['eye_conflicts']==1
    assert got['complete_eyes']==3
    assert got['phases']['readback_submit_to_fence_ready_ms']['median_ms']==7.
    assert got['stereo_pair_first_draw_to_last_done_ms']['n']==1
    assert got['stereo_pair_first_draw_to_last_done_ms']['median_ms']==15.


def test_cli_output_is_not_overwritten(trial):
    out=trial/'sealed-report.json'
    out.write_text('prior evidence')
    proc = subprocess.run([sys.executable,audit.__file__,str(trial),'--out',str(out)],
                          capture_output=True,text=True)
    assert proc.returncode==2
    assert out.read_text()=='prior evidence'
