import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "stage3"))
from compare_stereo_sonar_map import CLEARANCE_M, StereoWithSonar
from sonar_obstacle_evidence import SonarObstacleEvidence
from volume_planner import CertifiedSpace, Volume


def test_3d_search_reroutes_around_sonar_band_without_writing_voxels():
    voxels = np.zeros((28,28,28),dtype=np.int8)
    volume = Volume(voxels,(-2.8,-2.8,-2.8),.2,'local_ned')
    base = CertifiedSpace(volume,CLEARANCE_M)
    sonar = SonarObstacleEvidence(np.array([[0.,0.]]), np.array([.09]),
                                 np.array([[-.26,.26]]), np.array([1]), np.array([1]), 1)
    extended = StereoWithSonar(base,sonar)
    start,end = (-1.21,0.,0.),(1.21,0.,0.)
    assert base.edge_free(start,end)
    assert not extended.edge_free(start,end)
    rerouted = extended.plan(start,end)
    assert rerouted and rerouted[0] == start and rerouted[-1] == end
    assert all(extended.edge_free(a,b) for a,b in zip(rerouted,rerouted[1:]))
    assert np.array_equal(volume.voxels,voxels)
