"""Diagnose which cross-pipe probes got actual stereo depth support."""

import numpy as np

from guarded_stereo_rays import DEPTH_LIMIT_M, free_depth
from local_mapping_odom import FLIP


PIPE_PROBES_NED = {
    'upper_start': (.60, .0, 2.50),
    'upper_goal': (2.38, .24, 2.50),
    'lower_start': (.65, .0, 3.70),
    'lower_goal': (2.17, .24, 3.70),
    'under_pipe': (1.60, .0, 3.70),
}


# Separate diagnostic endpoint with room for the original net clearance.
# Keep the original upper_goal unchanged for comparison.
ALTERNATE_GOAL_NED = (2.52, .85, 2.50)

def classify_depth_support(view, local_ned_point, baseline):
    x,y,z = view.rotation.inv().apply(FLIP.apply(local_ned_point)-view.center)
    if z<=0.:
        return 'outside_image'
    fx,fy,cx,cy = view.k
    u,v = np.rint((fx*x/z+cx,fy*y/z+cy)).astype(int)
    h,w = view.depth.shape
    if not (0<=u<w and 0<=v<h):
        return 'outside_image'
    measured = view.depth[v,u]
    if not 0.<measured<=DEPTH_LIMIT_M:
        return 'no_screened_disparity'
    if free_depth(measured,fx*baseline)>=z:
        return 'inside_shortened_ray'
    return 'not_in_shortened_ray'


def pipe_view_coverage(views, baseline, start_ns, stop_ns):
    categories = ('approach_rear','ordinary_views','far_side_lookback')
    statuses = ('outside_image','no_screened_disparity','inside_shortened_ray','not_in_shortened_ray')
    counts = {name:{'views':0,'probes':{p:dict.fromkeys(statuses,0) for p in PIPE_PROBES_NED}}
              for name in categories}
    for view in views:
        if not start_ns<=view.tick<=stop_ns:
            continue
        heading_x = view.rotation.apply([0.,0.,1.])[0]
        if view.center[0] < -.08 and heading_x>.5:
            category = 'approach_rear'
        elif view.center[0]>1.60 and heading_x<.25:
            category = 'far_side_lookback'
        else:
            category = 'ordinary_views'
        row = counts[category]
        row['views'] += 1
        for name, point in PIPE_PROBES_NED.items():
            row['probes'][name][classify_depth_support(view,point,baseline)] += 1
    return dict(probes_ned=PIPE_PROBES_NED, views_by_region=counts,
                scope='measured screened single-pixel support before multi-view/conflict gates; never frees a voxel')
