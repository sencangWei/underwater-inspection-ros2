from pathlib import Path
import sys

import numpy as np

sys.path.insert(0,str(Path(__file__).resolve().parents[2] / "stage3"))
from run_native_3d_plan import query
from volume_planner import FREE, UNKNOWN, Volume


def test_query_preserves_flu_endpoints_and_certifies_every_segment():
    volume = Volume(np.full((20,20,20),FREE),(-1.,-1.,1.),.1,'local_ned')
    start,goal = (-.2,.1,1.8),(.2,.1,2.2)
    result = query(volume,start,goal)
    assert result['result']=='planned'
    assert result['all_segments_certified']
    assert result['path_ned_m'][0]==start
    assert result['path_ned_m'][-1]==goal
    assert result['path_map_xyz_m'][0]==[-.2,-.1,-1.8]
    assert result['path_map_xyz_m'][-1]==[.2,-.1,-2.2]


def test_query_distinguishes_certified_endpoints_from_unknown_barrier():
    cells = np.full((40,20,20),FREE)
    cells[19:21] = UNKNOWN
    volume = Volume(cells,(-2.,-1.,1.),.1,'local_ned')
    result = query(volume,(-1.,0.,2.),(1.,0.,2.))
    assert result['result']=='STOP'
    assert result['start_certified'] and result['goal_certified']
    assert not result['all_segments_certified']
    assert not result['path_ned_m']
