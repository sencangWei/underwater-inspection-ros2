"""Directional checks for rear map gaps, genuine obstructions and stopping."""
import math
from pathlib import Path
import sys

import numpy as np
import pytest

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from swept_clearance import SweptClearance
from volume_planner import FREE, OCCUPIED, UNKNOWN, Volume


def map_with(*states, origin=(-2.,-2.), size=(40,40), half_axes=(.420,.475)):
    volume = Volume(np.full((*size,2),FREE),(*origin,0.),.1,'local_ned')
    grid = volume.voxels[:,:,0].copy()
    for center,state in states:
        i,j,_ = volume.index((*center,0.))
        grid[i,j] = state
    return SweptClearance(volume,grid,half_axes=half_axes),grid


def test_rear_only_unknown_in_exact_start_footprint_does_not_block_forward():
    checker, grid = map_with(((-.45,.05),UNKNOWN),((-.55,.05),UNKNOWN))
    before = grid.copy()
    result = checker.check((0.,0.),0.,((.16,0.,0.),(.27,0.,0.)))
    assert result.allowed and result.reason=='clear'
    assert result.initial_only_unknown_cells==1
    assert result.new_unknown_cells==0
    np.testing.assert_array_equal(grid,before)
    # It was neither cleared in-place nor added to an exemption for the next
    # independently sourced position and direction.
    back = checker.check((.16,0.),0.,((0.,0.,0.),))
    assert not back.allowed and back.reason=='unknown_new'


@pytest.mark.parametrize('unknown_at,poses',[
    ((.55,.05),((.16,0.,0.),)),
    ((.65,.05),((.16,0.,0.),(.27,0.,0.))),  # reachable only in braking
    ((-.05,.55),((0.,.16,0.),)),
    ((-.55,.05),((-.15,0.,0.),)),
])
def test_unknown_on_forward_side_reverse_or_braking_sweep_blocks(unknown_at,poses):
    checker,_ = map_with((unknown_at,UNKNOWN))
    result = checker.check((0.,0.),0.,poses)
    assert not result.allowed and result.reason=='unknown_new'
    assert result.new_unknown_cells==1


def test_new_yaw_sweep_includes_intermediate_tail_corners():
    # A long narrow footprint fits both endpoints here but not the yaw arc.
    checker,_ = map_with(((.35,.35),OCCUPIED),half_axes=(.60,.12))
    assert checker.check((0.,0.),0.,((0.,0.,0.),)).allowed
    assert checker.check((0.,0.),math.pi/2,((0.,0.,math.pi/2),)).allowed
    swept = checker.check((0.,0.),0.,((0.,0.,math.pi/2),))
    assert not swept.allowed and swept.reason=='occupied'


def test_known_occupancy_blocks_even_when_inside_initial_rear_footprint():
    checker,_ = map_with(((-.45,.05),OCCUPIED))
    result = checker.check((0.,0.),0.,((.16,0.,0.),))
    assert not result.allowed and result.occupied_cells==1
    assert result.reason=='occupied'


def test_closed_cell_boundaries_and_out_of_grid_are_not_traversable():
    checker,_ = map_with(((.65,.05),OCCUPIED),half_axes=(.40,.40))
    assert checker.check((0.,0.),0.,((.2,0.,0.),)).reason=='occupied'
    checker,_ = map_with(origin=(0.,-2.))
    assert checker.check((.42,0.),0.,((.60,0.,0.),)).reason=='outside_grid'


def test_explicit_unknown_padding_exemption_does_not_allow_entering_padding():
    volume = Volume(np.full((25,30,2),FREE),(-1.,-1.5,0.),.1,'local_ned')
    slab = volume.voxels[:,:,0].copy()
    slab[:6] = UNKNOWN
    checker = SweptClearance(volume,slab)
    # The observed map begins at -0.4 m. A little of the already occupied
    # initial footprint is over UNKNOWN padding, but moving north adds none.
    assert checker.check((0.,0.),0.,((.20,0.,0.),)).allowed
    assert checker.check((0.,0.),0.,((-.20,0.,0.),)).reason=='unknown_new'


def test_exemption_is_relative_to_first_footprint_not_each_segment_end():
    checker,_ = map_with(((.55,.05),UNKNOWN))
    result = checker.check((0.,0.),0.,((.10,0.,0.),(.21,0.,0.),(.10,0.,0.)))
    assert not result.allowed and result.new_unknown_cells==1


def test_optional_detail_indices_match_default_counts_and_preserve_grid():
    checker,grid = map_with(((-.45,.05),UNKNOWN),((.55,.05),UNKNOWN),((.55,-.05),OCCUPIED))
    args = ((0.,0.),0.,((.18,0.,0.),))
    plain, detailed = checker.check(*args),checker.check(*args,details=True)
    assert plain.cells is None
    assert detailed.reason==plain.reason=='occupied'
    assert len(detailed.cells.occupied)==plain.occupied_cells==1
    assert len(detailed.cells.new_unknown)==plain.new_unknown_cells==1
    assert len(detailed.cells.initial_only_unknown)==plain.initial_only_unknown_cells==1
    assert grid[detailed.cells.occupied[0]]==OCCUPIED
    assert all(grid[i]==UNKNOWN for i in detailed.cells.new_unknown+detailed.cells.initial_only_unknown)


def test_convex_envelope_covers_non_checkpoint_drift_combinations():
    checker,_ = map_with(((.15,.15),UNKNOWN),half_axes=(.12,.09))
    endpoints = ((.40,0.,0.),(.40,.40,0.))
    assert checker.check((0.,0.),0.,endpoints).allowed
    assert checker.check((0.,0.),0.,endpoints,convex_envelope=True).reason=='unknown_new'
    assert checker.check((0.,0.),0.,((.2,0.,.02),),convex_envelope=True).reason=='invalid_motion'


@pytest.mark.parametrize('start,yaw,poses',[
    ((0.,0.),float('nan'),[(.2,0.,0.)]),
    ((0.,0.),0.,[]),
    ((0.,0.),0.,[(float('inf'),0.,0.)]),
    ((0.,0.),0.,[(1e99,0.,0.)]),
    ((0.,0.),0.,((.2,0.,0.) for _ in range(65))),
])
def test_bad_or_unbounded_motion_rejects(start,yaw,poses):
    checker,_ = map_with()
    assert checker.check(start,yaw,poses).reason=='invalid_motion'
