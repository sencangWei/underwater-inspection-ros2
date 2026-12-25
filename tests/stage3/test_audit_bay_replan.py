from pathlib import Path
import sys

import numpy as np
import pytest

pytest.importorskip('octomap_msgs.msg')
sys.path.insert(0,str(Path(__file__).resolve().parents[2] / "stage3"))
from audit_bay_replan import blocker_types
from volume_planner import CertifiedSpace, FREE, OCCUPIED, UNKNOWN, Volume


def test_blocker_types_explains_the_existing_certificate_without_changing_it():
    cells = np.full((31,31,31),FREE)
    cells[21,15,15],cells[15,22,15],cells[15,15,23] = OCCUPIED,UNKNOWN,UNKNOWN
    volume = Volume(cells,[0,0,0],.1,'local_ned')
    point = volume.center((15,15,15))
    assert not CertifiedSpace(volume,.55).contains(point)
    assert blocker_types(volume,point) == {'unknown':1,'occupied':1,'border':False}
    assert blocker_types(volume,point,np.array([0.,1.,0.]))['unknown_along_goal_axis'] == {
        'front':1,'rear':0,'side':0}
    assert blocker_types(volume,point,np.array([0.,-1.,0.]))['unknown_along_goal_axis'] == {
        'front':0,'rear':1,'side':0}
    edge = volume.center((2,15,15))
    assert not CertifiedSpace(volume,.55).contains(edge)
    assert blocker_types(volume,edge) == {'unknown':0,'occupied':0,'border':True}
