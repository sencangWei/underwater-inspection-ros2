from pathlib import Path
import math
import sys
from types import SimpleNamespace

import pytest

sys.path.insert(0,str(Path(__file__).resolve().parents[2] / "stage3"))

from run_b0_costmap_replay import (
    FRAME, cell, path_clear, path_contacts, planner_config, positive_probe, snapshot,
    traversable_components, window_stats,
)


def grid(values, *, width=3, height=3, frame=FRAME, origin_x=-.05):
    pose = SimpleNamespace(position=SimpleNamespace(x=origin_x,y=-.05),
                           orientation=SimpleNamespace(x=0.,y=0.,z=0.,w=1.))
    info = SimpleNamespace(width=width,height=height,origin=pose,resolution=.1)
    return SimpleNamespace(header=SimpleNamespace(frame_id=frame),info=info,data=values)


def test_grid_size_expansion_in_unknown_does_not_count_as_new_content():
    first = grid([0,100,-1,-1],width=2,height=2)
    expanded = grid([0,100,-1,-1,-1,-1],width=3,height=2)
    _,original,_ = snapshot(first)
    detail,later,_ = snapshot(expanded)
    assert original == later == {(0,0):0,(100_000,0):100}
    assert detail['unknown_cells'] == 4
    assert detail['occupied_cells'] == 1


def test_half_cell_world_centres_do_not_alias_in_update_counts():
    first = grid([0,100,0,-1,-1,-1],width=3,height=2,origin_x=0.)
    detail, before, _ = snapshot(first)
    _, after, _ = snapshot(grid([0,0,0,-1,-1,-1],width=3,height=2,origin_x=0.))
    assert len(before) == detail['observed_cells'] == 3
    assert detail['occupied_cells'] == 1
    assert before != after


def test_invalid_geometry_or_frame_is_rejected():
    with pytest.raises(ValueError,match='dimensions'):
        snapshot(grid([0,100]))
    with pytest.raises(ValueError,match='stage3_map'):
        snapshot(grid([0]*9,frame='world_ned'))


def test_unknown_inscribed_and_lethal_interrupt_path():
    detail,_,_ = snapshot(grid([0]*9))
    x = [(0.,0.),(.2,0.)]
    assert path_clear(detail,[0]*9,x)
    for cost in (253,254,255):
        assert not path_clear(detail,[0,cost]+[0]*7,x)
    assert not path_clear(detail,[0]*9,[(0.,0.),(.5,0.)])
    assert cell(detail,[0]*9,(-.2,0.)) is None


def test_repeated_costmap_publications_do_not_inflate_rate():
    ticks = [0,1_000_000_000,1_800_000_000,2_000_000_000,3_000_000_000]
    rows = [dict(source_ns=t,content_changed=c) for t,c in zip(ticks,[True,False,True,True,False])]
    assert window_stats(rows,ticks[1],ticks[-1],'source_ns') == {
        'messages':4,'content_changes':2,'content_hz':1.
    }


def test_traversable_component_does_not_wrap_rows_or_bridge_unknown():
    detail,_,_ = snapshot(grid([0]*9))
    costs = [255,255,0,0,253,255,0,0,254]
    assert traversable_components(detail,costs) == {
        'traversable_cells':4,'components':2,'largest_component_cells':3
    }


def test_positive_probe_endpoints_are_in_observed_interior_not_unknown():
    detail,_,_ = snapshot(grid([0]*49,width=7,height=7))
    values = [0]*49
    values[2*7+3] = values[3*7+3] = values[4*7+3] = 254
    start,goal = positive_probe(detail,values,(.2,.3))
    assert cell(detail,values,start) == cell(detail,values,goal) == 0
    assert not path_clear(detail,values,[start,goal])
    for point in (start,goal):
        indices = [(v-origin)/detail['resolution'] for v,origin in zip(point,detail['origin'])]
        assert all(math.floor(i) == math.floor(i+.5) for i in indices)


def test_smac_comparison_keeps_grid_unknown_gate_and_disables_smoothing():
    baseline = planner_config('navfn')
    tested = planner_config('smac2d')
    assert tested['global_costmap'] == baseline['global_costmap']
    params = tested['planner_server']['ros__parameters']['GridBased']
    assert params['allow_unknown'] is False and params['tolerance'] == 0
    assert params['smoother']['max_iterations'] == 0


def test_forbidden_point_diagnostics_distinguish_unknown_and_inflated():
    detail,_,_ = snapshot(grid([0]*9))
    values = [0,255,253]+[0]*6
    contacts = path_contacts(detail,values,[(0.,0.),(.2,0.)])
    assert set(contacts['cost_counts']) == {'253','255'}
    assert contacts['first']['cost'] == 255
