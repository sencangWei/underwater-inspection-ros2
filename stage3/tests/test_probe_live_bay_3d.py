"""Focus on time/frame gates of the log-only live route probe."""
import json
from pathlib import Path
import sys

import numpy as np
from scipy.spatial.transform import Rotation

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from probe_live_bay_3d import ENDPOINTS, latest_task, stable_alignment


def tf(translation=(0.,0.,0.), pitch=0.):
    return Rotation.from_euler('y',pitch),np.array(translation)


def test_native_map_needs_stable_bracketing_tf_within_point_one_second():
    tick=1_000_000_000
    assert stable_alignment({tick-50_000_000:tf()},tick) is None
    assert stable_alignment({tick-100_000_001:tf(),tick+1:tf()},tick) is None
    assert stable_alignment({tick-1:tf(),tick+1:tf(pitch=.01)},tick) is None
    one={tick-1:tf(),tick+30_000_000:tf()}
    alignment=stable_alignment(one,tick)
    assert alignment[-1]==(tick-1,tick+30_000_000)
    assert stable_alignment({tick:tf()},tick)[-1]==(tick,tick)


def test_open_pilot_log_can_be_read_without_changing_query(tmp_path):
    path=tmp_path/'pilot.jsonl'
    assert latest_task(path)==(None,None)
    rows=[{'event':'run_started','source_ns':3},{'event':'task_started','source_ns':5}]
    path.write_text(''.join(json.dumps(x)+'\n' for x in rows)+'{"event":"ta')
    assert latest_task(path)==(5,None)
    written=path.read_text().splitlines()[:2]
    path.write_text('\n'.join(written+[json.dumps({'event':'task_finished','source_ns':10})]))
    assert latest_task(path)==(5,10)
    assert ENDPOINTS==((.85,-.15,3.25),(2.40,1.10,3.25))
