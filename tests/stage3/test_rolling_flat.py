from pathlib import Path
import sys

import numpy as np
import pytest

ROOT=Path(__file__).resolve().parents[2]
sys.path[:0]=[str(ROOT/'stage3'),str(ROOT/'stage4')]
from rolling_flat import RollingFlat, forward_route_direction
from rolling_motion import DRIVE_LIMIT_N, stopping_m, velocity_wrench
from volume_planner import FREE, OCCUPIED, UNKNOWN, Volume


def lattice():
    return Volume(np.full((31,31,5),FREE),(-1.5,-1.5,2.),.1,'local_ned')


def test_rolling_uses_known_front_without_demanding_known_rear_or_goal():
    volume=lattice()
    slab=volume.voxels[:,:,0].copy()
    slab[11,13:18]=UNKNOWN    # west/rear of the current NED footprint
    slab[23:,:]=UNKNOWN       # unobserved final goal does not block a known prefix
    plan=RollingFlat(volume,slab,lambda p:p,lambda p:p,2.5)
    goal=(1.4,0.,2.5)
    target,kind,check=plan.step((0.,0.,2.5),(0.,0.,0.),np.zeros(6),goal)
    assert target==pytest.approx((.10,0.,2.5)) and kind=='local_observed_step'
    assert check.initial_only_unknown_cells>0 and check.new_unknown_cells==0


@pytest.mark.parametrize('state',[UNKNOWN,OCCUPIED])
def test_rolling_requires_free_distance_beyond_the_commanded_point(state):
    volume=lattice()
    slab=volume.voxels[:,:,0].copy()
    slab[20,:]=state
    whole=RollingFlat(volume,slab,lambda p:p,lambda p:p,2.5)
    check=whole.motion_result((0.,0.,2.5),(0.,0.,0.),np.zeros(6),np.array([1.,0.]),.1)
    assert not check.allowed
    assert check.reason==('unknown_new' if state==UNKNOWN else 'occupied')


def test_drive_cap_and_active_braking_are_distinct():
    assert np.linalg.norm(velocity_wrench(0.,(0.,0.),(.10,.10)))<=DRIVE_LIMIT_N+1e-9
    assert np.dot(velocity_wrench(0.,(.06,.02),(0.,0.),brake=True),(.06,.02))<0.
    assert stopping_m(.06)>.108


def test_sparse_nav2_route_does_not_chase_a_point_behind_its_projection():
    route=((0.,0.,2.5),(1.,0.,2.5),(2.,.2,2.5))
    assert forward_route_direction(np.array([.40,.06]),route)==pytest.approx(
        np.arctan2(-.06,.16))


def test_known_route_can_nudge_a_heading_but_never_bypass_sweep():
    volume=lattice()
    slab=volume.voxels[:,:,0].copy()
    goal=(.8,0.,2.5)
    route=((0.,0.,2.5),goal)
    slab[22,19]=OCCUPIED
    plan=RollingFlat(volume,slab,lambda p:p,lambda p:p,2.5,route)
    start=route[0]
    attitude=(0.,0.,0.)
    assert not plan.motion_result(start,attitude,np.zeros(6),np.array([1.,0.]),.1).allowed
    target,kind,check=plan.step(start,attitude,np.zeros(6),goal,path_only=True)
    assert kind=='nav2_clearance_adjusted_segment' and check.allowed
    assert target[0]>0.
    slab[20:,:]=OCCUPIED
    blocked=RollingFlat(volume,slab,lambda p:p,lambda p:p,2.5,route)
    target,kind,check=blocked.step(start,attitude,np.zeros(6),goal,path_only=True)
    assert target is None and kind=='occupied' and not check.allowed
