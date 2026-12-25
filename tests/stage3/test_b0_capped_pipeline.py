from pathlib import Path
import sys
from types import SimpleNamespace as NS

import pytest
import yaml

sys.path.insert(0,str(Path(__file__).resolve().parents[2] / "stage3"))
from run_b0_capped_pipeline import COSTMAP, FRAME, GRID, OCTOMAP_3D_TOPIC, PLAY_TOPICS, RECORD, costmap_state, verify_caps


@pytest.mark.parametrize('name,cores,mem', [
    ('orin_nano_8gb_candidate.yaml',6,8),
    ('orin_nx_16gb_candidate.yaml',8,16),
])
def test_declared_profiles_match_only_exact_cgroup_limits(name,cores,mem):
    p = yaml.safe_load((Path(__file__).resolve().parents[2] / "stage3"/'config'/name).read_text())
    values = {'cpu.max':f'{cores*100000} 100000','memory.max':str(mem*1024**3),'memory.swap.max':'0'}
    verify_caps(p,values)
    for wrong in ({'cpu.max':'max 100000'},{'cpu.max':'500000 100000'},
                  {'memory.max':str(7*1024**3)},{'memory.swap.max':'max'}):
        with pytest.raises(ValueError,match='effective cgroup'):
            verify_caps(p,values|wrong)


def grid(res, values, x=0.):
    pose = NS(position=NS(x=x,y=0.),orientation=NS(x=0.,y=0.,z=0.,w=1.))
    return NS(header=NS(frame_id=FRAME),metadata=NS(origin=pose,resolution=res,size_x=len(values),size_y=1),
              data=values)


@pytest.mark.parametrize('res',[.1,.2])
def test_unknown_padding_does_not_trigger_map_change_or_alias_cells(res):
    a = costmap_state(grid(res,[0,253,0]),res)[2]
    b = costmap_state(grid(res,[255,0,253,0,255],x=-res),res)[2]
    assert len(a)==3 and a==b
    assert costmap_state(grid(res,[0,0,0]),res)[2]!=a
    with pytest.raises(ValueError,match='geometry'):
        costmap_state(grid(res,[0,253,0]),.3)


def test_benchmark_rebuilds_maps_rather_than_replaying_them():
    assert set(PLAY_TOPICS) == {
        '/clock','/bluerov2/stereo/left/image_color','/bluerov2/stereo/left/camera_info',
        '/bluerov2/stereo/right/image_color','/bluerov2/stereo/right/camera_info',
        '/stage2/feedback/odometry','/stage2/feedback/status',
    }
    assert {GRID,OCTOMAP_3D_TOPIC,COSTMAP} <= set(RECORD)
    assert not {GRID,OCTOMAP_3D_TOPIC,COSTMAP}.intersection(PLAY_TOPICS)
