from pathlib import Path
import sys

import numpy as np
import pytest

STAGE3 = Path(__file__).resolve().parents[2] / "stage3"
sys.path.insert(0,str(STAGE3))
sys.path.insert(0,str(STAGE3.parent/'stage4'))
from flat_nav2 import (GRID_TOPIC, FRAME, grid_message, matching_costmap, planner_config,
                       planner_jobs, route_ned, slab_cells)
from volume_planner import FREE, OCCUPIED, UNKNOWN, Volume


def test_slab_checks_all_intersecting_depth_cells_and_observed_bounds():
    cells = np.full((2,3,4),FREE)
    cells[0,1,1] = UNKNOWN
    cells[0,2,0] = OCCUPIED  # outside [3.1,3.3)
    cells[1,0,2] = OCCUPIED
    cells[1,0,1] = UNKNOWN   # occupied still wins
    volume = Volume(cells,[1.,-2.,3.],.1,'local_ned')
    assert slab_cells(volume,3.2,.1).tolist()==[[FREE,UNKNOWN,FREE],[OCCUPIED,FREE,FREE]]
    assert slab_cells(volume,2.99,.07).tolist()==[[UNKNOWN,UNKNOWN,OCCUPIED],[UNKNOWN,UNKNOWN,UNKNOWN]]
    assert (slab_cells(volume,2.,.1)==UNKNOWN).all()
    assert (slab_cells(volume,4.,.1)==UNKNOWN).all()
    with pytest.raises(ValueError):
        slab_cells(volume,3.2,0.)


def test_grid_transposes_north_and_reflects_east_without_restamping():
    pytest.importorskip('nav_msgs.msg')
    cells = np.asarray([[[OCCUPIED],[FREE],[UNKNOWN]],[[FREE],[OCCUPIED],[FREE]]])
    volume = Volume(cells,[1.,-2.,3.],.1,'local_ned')
    msg = grid_message(volume,37_123_456_789,3.05,.049)
    assert msg.header.frame_id==FRAME
    assert (msg.header.stamp.sec,msg.header.stamp.nanosec)==(37,123456789)
    assert msg.header.stamp==msg.info.map_load_time
    assert (msg.info.height,msg.info.width)==(3,2)
    assert (msg.info.origin.position.x,msg.info.origin.position.y)==pytest.approx((1.,1.7))
    assert list(msg.data)==[-1,0,0,100,100,0]


def test_smac_config_preserves_unknown_gate_and_launches_planner_only(tmp_path):
    config = planner_config()
    ros_params = config['planner_server']['ros__parameters']
    costmap = config['global_costmap']['global_costmap']['ros__parameters']
    assert ros_params['GridBased']['plugin']=='nav2_smac_planner/SmacPlanner2D'
    assert ros_params['GridBased']['allow_unknown'] is False
    assert costmap['track_unknown_space'] is True
    assert costmap['global_frame']==FRAME
    assert costmap['octomap_projection']['map_topic']==GRID_TOPIC
    assert costmap['octomap_projection']['footprint_clearing_enabled'] is False
    commands = planner_jobs(tmp_path/'nav2.yaml')
    assert set(commands)=={'flat_nav2_planner','flat_nav2_lifecycle'}
    assert '/tf:=/stage3/live_tf' in commands['flat_nav2_planner']
    assert 'node_names:=[planner_server]' in commands['flat_nav2_lifecycle']


def test_known_fixture_uses_body_width_and_bounded_soft_cost_without_altering_sensed_map():
    from flat_nav2 import KNOWN_GRID_TOPIC
    from swept_clearance import B0_HALF_AXES_M

    def grid(known):
        return planner_config(known_fixture=known)['global_costmap']['global_costmap']['ros__parameters']

    assert grid(True)['octomap_projection']['map_topic']==KNOWN_GRID_TOPIC
    assert grid(True)['robot_radius']==pytest.approx(max(B0_HALF_AXES_M))
    assert grid(True)['inflation']['inflation_radius']==.85
    assert grid(True)['inflation']['cost_scaling_factor']==8.
    assert grid(True)['track_unknown_space'] is True
    assert grid(False)['robot_radius']==.4
    assert grid(False)['inflation']['cost_scaling_factor']==3.


def test_costmap_gate_rejects_incompatible_timestamps_geometry_and_content():
    pytest.importorskip('nav2_msgs.msg')
    from nav2_msgs.msg import Costmap

    cells = np.asarray([[[FREE]],[[UNKNOWN]],[[OCCUPIED]]])
    volume = Volume(cells,[0.,0.,0.],.1,'local_ned')
    grid = grid_message(volume,30_000_000_001,.05,.049)
    cm = Costmap(header=grid.header,data=[253,255,254])
    cm.metadata.size_x,cm.metadata.size_y = grid.info.width,grid.info.height
    cm.metadata.resolution,cm.metadata.origin = grid.info.resolution,grid.info.origin
    assert matching_costmap(cm,grid)
    cm.data = [253,253,254]   # inflation may overwrite adjacent unknown with lethal-cost footprint.
    assert matching_costmap(cm,grid)
    for wrong in ([253,1,254],[255,255,254],[253,255,250],[254,255,254]):
        cm.data = wrong
        assert not matching_costmap(cm,grid)
    cm.data = [253,255,254]
    from builtin_interfaces.msg import Time
    cm.header = type(grid.header)(stamp=Time(sec=29),frame_id=FRAME)
    assert not matching_costmap(cm,grid)
    cm.header.stamp.sec = 31
    cm.metadata.size_x += 1
    assert not matching_costmap(cm,grid)


def test_route_converts_depth_and_keeps_exact_start_and_goal():
    pytest.importorskip('geometry_msgs.msg')
    from geometry_msgs.msg import PoseStamped
    from nav_msgs.msg import Path
    from std_msgs.msg import Header

    path = Path(header=Header(frame_id=FRAME))
    for x,y in ((1.05,1.75),(1.15,1.85),(1.25,1.85)):
        pose = PoseStamped(header=Header(frame_id=FRAME))
        pose.pose.position.x,pose.pose.position.y = x,y
        path.poses.append(pose)
    start,goal = (1.,-1.71,3.),(1.29,-1.87,3.)
    found = route_ned(path,start,goal,.1)
    assert found[0]==start and found[-1]==goal
    assert found[2]==(1.15,-1.85,3.)
    assert not route_ned(path,start,(1.4,-1.87,3.),.1)
    path.poses[1].header.frame_id = 'wrong'
    assert not route_ned(path,start,goal,.1)
