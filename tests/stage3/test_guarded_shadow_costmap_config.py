from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "stage3"))
from run_b0_costmap_replay import (
    FRAME, MAP, SHADOW_FRAME, SHADOW_MAP, planner_config,
)


def test_local_shadow_costmap_preserves_frame_and_unknown_policy():
    classic = planner_config('smac2d')
    shadow = planner_config('smac2d',guarded_shadow=True)
    raw = classic['global_costmap']['global_costmap']['ros__parameters']
    isolated = shadow['global_costmap']['global_costmap']['ros__parameters']
    assert raw['global_frame']==FRAME and raw['octomap_projection']['map_topic']==MAP
    assert isolated['global_frame']==SHADOW_FRAME
    assert isolated['octomap_projection']['map_topic']==SHADOW_MAP
    assert isolated['track_unknown_space'] is True
    assert isolated['octomap_projection']['footprint_clearing_enabled'] is False
    assert shadow['planner_server']['ros__parameters']['GridBased']['allow_unknown'] is False
