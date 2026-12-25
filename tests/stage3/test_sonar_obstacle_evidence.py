import math
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from stage3.sonar_obstacle_evidence import BeamEnvelope, SonarObstacleEvidence


def test_measured_envelope_bounds_sampled_sector_at_various_attitudes():
    envelope = BeamEnvelope(math.radians(1), math.radians(12.5), .0193)
    rho, yaw = 3.2,.37
    central = rho*np.array((math.cos(yaw), math.sin(yaw), 0.))
    for rpy in ((0.,0.,0.),(.2,-.3,.8),(1.2,.6,-1.1)):
        axes = Rotation.from_euler('xyz',rpy).as_matrix()
        h, z = envelope.offsets(central,axes)
        for a in np.linspace(-envelope.half_horizontal_rad,envelope.half_horizontal_rad,9)+yaw:
            for b in np.linspace(-envelope.half_vertical_rad,envelope.half_vertical_rad,9):
                bearing = np.array((math.cos(a)*math.cos(b),math.sin(a)*math.cos(b),math.sin(b)))
                for r in (rho-envelope.half_bin_m,rho+envelope.half_bin_m):
                    error = axes@(r*bearing-central)
                    assert np.linalg.norm(error[:2])<=h+1e-10
                    assert abs(error[2])<=z+1e-10


def arrays(xyz, z, tick, sweeps):
    return dict(xyz=np.array(xyz,dtype=float), possible_z_m=np.array(z,dtype=float),
                horizontal_margin_m=np.full(len(xyz),.10), tick_ns=np.asarray(tick,dtype=np.int64),
                sweep_id=np.asarray(sweeps,dtype=np.int64), anchor_tick_ns=np.int64(10),
                frame='stage3_odom', support_sweeps=np.full(len(xyz),9))


def test_requires_two_distinct_time_separated_sweeps_at_compatible_heights():
    raw = arrays([[0,0,-2],[.1,0,-2],[0,0,-3],[0,0,-3],
                  [2,0,-2],[2.05,0,-2],[4,0,-2],[4.05,0,-2]],
                 [[-2.2,-1.8],[-2.2,-1.8],[-3.2,-2.8],[-3.2,-2.8],
                  [-2.2,-1.8],[-2.2,-1.8],[-2.2,-1.8],[-2.2,-1.8]],
                 [10,2_000_000_010,100,2_100_000_010,10,2_000_000_010,10,100],
                 [0,1,0,0,0,0,0,1])
    a = SonarObstacleEvidence.from_outline(raw)
    assert a.xy_m.tolist()==[[0.,0.],[.1,0.]]
    prefix = SonarObstacleEvidence.from_outline(raw,through_tick_ns=1_500_000_010)
    assert not len(prefix.xy_m)
    assert not prefix.blocks_edge((-1,0,-2),(1,0,-2),.15)


def test_segment_requires_simultaneous_depth_and_horizontal_overlap():
    raw = arrays([[0,0,-2],[.05,0,-2]],[[-2.2,-1.8]]*2,[10,2_000_000_010],[0,1])
    layer = SonarObstacleEvidence.from_outline(raw)
    assert layer.blocks_edge((-1,0,-2),(1,0,-2),.15)
    assert layer.blocks_edge((-1,0,-2.30),(1,0,-2.30),.15)
    assert not layer.blocks_edge((-1,0,-1),(1,0,-1),.15)
    assert not layer.blocks_edge((-1,0,-3),(1,0,-3),.15)
    assert not layer.blocks_edge((-2,0,-2),(1,0,-.8),.15)
    assert not layer.blocks_edge((1,0,-.8),(-2,0,-2),.15)
    assert layer.blocks_edge((0,.08,-2.5),(0,.08,-1.5),.15)
    assert layer.blocks_edge((0,.08,-2.),(0,.08,-2.),.15)


def test_scene_parameters_are_read_not_assumed(tmp_path):
    path = Path(tmp_path)/'robot.scn'
    path.write_text('<robot><sensor name="msis" type="msis">'
                    '<specs horizontal_beam_width="4" vertical_beam_width="30" bins="5"/>'
                    '<settings range_min="1" range_max="3"/></sensor></robot>')
    envelope = BeamEnvelope.from_scene(path)
    assert np.allclose([envelope.half_horizontal_rad,envelope.half_vertical_rad,envelope.half_bin_m],
                       [math.radians(2.),math.radians(15.),.25])
