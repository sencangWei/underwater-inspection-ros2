from pathlib import Path
import sys

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "stage3"))
from audit_b0_pipe_native import coverage, Volume


def test_pipe_coverage_diagnostic_never_modifies_occupancy():
    cells = np.full((16,16,16),-1,dtype=np.int8)
    cells[2:-2,2:-2,2:-2] = 0
    cells[8] = 1
    cells[8,0:2] = -1
    vol = Volume(cells,[0,0,0],.10,'local_ned')
    ret = coverage(vol,[(.85,.85,.85), (99.,0.,0.)])
    assert ret['max_if_only_unknown_blocked_m']>ret['max_clearance_m']
    assert ret['endpoints'][0]['state']=='occupied'
    assert ret['endpoints'][0]['clearance_m']==0
    assert ret['endpoints'][1]['state']=='outside'
    assert np.array_equal(cells,vol.voxels)
