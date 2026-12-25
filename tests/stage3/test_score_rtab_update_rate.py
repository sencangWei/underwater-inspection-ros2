from pathlib import Path
import sys

import pytest
from nav_msgs.msg import OccupancyGrid

pytest.importorskip('rtabmap_msgs.msg')
sys.path.insert(0,str(Path(__file__).resolve().parents[2] / "stage3"))
from score_rtab_update_rate import changes,moving_intervals,observed_cell_states


def grid(x,y,width,height,values):
    g=OccupancyGrid()
    g.header.frame_id='stage3_map'
    g.info.resolution=.1
    g.info.width,g.info.height=width,height
    g.info.origin.position.x,g.info.origin.position.y=x,y
    g.info.origin.orientation.w=1.
    g.data=values
    return g


def test_padding_and_numeric_jitter_do_not_count_as_fresh_geometry():
    a,lattice=observed_cell_states(grid(-.05,-.05,2,1,[100,0]))
    b,_=observed_cell_states(grid(-.15000004,-.05,3,1,[-1,100,0]),lattice)
    assert a==b
    c,_=observed_cell_states(grid(-.15,-.05,3,1,[-1,0,0]),lattice)
    assert changes(b,c)=={'known_states_changed':1,'new_known':0,'lost_known':0}


def test_moved_off_lattice_grid_does_not_get_rounded_silently():
    _,lattice=observed_cell_states(grid(-.05,-.05,1,1,[100]))
    with pytest.raises(ValueError,match='different occupancy lattice'):
        observed_cell_states(grid(-.0401,-.05,1,1,[100]),lattice)


def test_move_window_separates_tracking_gap_from_still_vehicle():
    lo=1_000_000_000
    p={lo:(0.,0.),lo+100_000_000:(.05,0.),lo+200_000_000:(0.,0.),
       lo+750_000_000:(0.,.05)}
    p={k:v for k,v in reversed(list(p.items()))}
    cats,sec=moving_intervals(p,lo,lo+850_000_000)
    assert cats[lo+100_000_000]==cats[lo+750_000_000]=='moving'
    assert sec==pytest.approx({'moving':.1,'slow_or_still':.1,'unknown_pose':.65})
