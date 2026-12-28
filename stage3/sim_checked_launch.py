"""Stonefish-only fixed launch inspection. No vehicle motion or world map output."""
from xml.etree import ElementTree as ET

import numpy as np
from scipy.ndimage import maximum_filter

RADIUS, LENGTH, BUFFER = 1., .5, .2
DEPTH = 2.5


def check_launch(world):
    """Runner preflight. Require the larger bounding box to be obstacle-free."""
    from flat_known_fixture import _reject_intersection, _vec

    scene = ET.parse(world).getroot()
    allowed = {'include', 'static', 'animated', 'robot', 'glue', 'looks',
               'environment', 'materials', 'contact'}
    includes = [e for e in scene.findall('include')
                if e.get('file') != 'data/worlds/common/visual.scn']
    if (any(e.tag not in allowed for e in scene) or len(includes) != 1
            or includes[0].find("arg[@name='vehicle_name'][@value='bluerov2']") is None):
        raise ValueError('unexpected checked launch scenario')
    spawn = _vec(includes[0].find("arg[@name='xyz']"), 'value')
    rpy = _vec(includes[0].find("arg[@name='rpy']"), 'value')
    if spawn[2] != DEPTH or rpy.any():
        raise ValueError('checked launch requires aligned B0 spawn at 2.5 m')
    lo = spawn - (RADIUS + BUFFER)
    hi = spawn + (RADIUS + BUFFER) + [LENGTH, 0., 0.]
    for obj in scene.findall('static'):
        _reject_intersection(obj, obj.find('world_transform'), lo, hi)
    for obj in scene.findall('robot'):
        link = obj.find('base_link')
        if obj.get('fixed') != 'true' or len(obj) != 2 or link is None:
            raise ValueError('unexpected additional robot')
        origin = link.find('origin')
        if _vec(origin,'xyz').any() or _vec(origin,'rpy').any():
            raise ValueError('unsupported support offset')
        _reject_intersection(link, obj.find('world_transform'), lo, hi)
    for obj in scene.findall('animated'):
        poses = obj.findall('trajectory/keypoint')
        origin = obj.find('origin')
        if (not poses or _vec(origin,'xyz').any() or _vec(origin,'rpy').any()
                or any(not np.array_equal(_vec(p,k), _vec(poses[0],k))
                       for p in poses for k in ('xyz', 'rpy'))):
            raise ValueError('checked launch requires a static world')
        _reject_intersection(obj, poses[0], lo, hi)
    return dict(frame='stage3_odom', center=[0.,0.,-DEPTH], radius=RADIUS,
                forward=LENGTH, buffer=BUFFER, source='simulator preflight')


def overlay(state, origin, conflicts):
    """Use only fully enclosed 10 cm cells. Never modify the measured grid."""
    x, y, z = [o + (np.arange(n)+.5)*.1 for o,n in zip(origin, state.shape)]
    dx = np.maximum(0., abs(x-LENGTH/2) + .05-LENGTH/2)
    d2 = (dx[:,None,None]**2 + (abs(y)+.05)[None,:,None]**2
          + (abs(z+DEPTH)+.05)[None,None,:]**2)
    guard = maximum_filter((state == 1) | conflicts, size=7)
    result = state.copy()
    result[(state == -1) & ~guard & (d2 <= RADIUS**2)] = 0
    return result


def bright_islands(gray):
    """Compact, high-contrast backscatter candidates in a rectified image."""
    import cv2
    kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (19, 19))
    peaks = cv2.morphologyEx(gray, cv2.MORPH_TOPHAT, kernel)
    _, ids, stats, _ = cv2.connectedComponentsWithStats((peaks >= 24).astype(np.uint8))
    w, h, area = stats[:, 2:].T
    isolated = ((np.maximum(w,h) <= 16) & (np.maximum(w,h) <= 2*np.minimum(w,h))
                & (area >= .4*w*h))
    isolated[0] = False
    return cv2.dilate(isolated[ids].astype(np.uint8), np.ones((9,9), np.uint8)).astype(bool)


def stereo_clutter(left, right, u, v, disparity):
    """Flag weak stereo samples near compact bright blobs in BOTH eyes."""
    xr = np.rint(u-disparity).astype(int)
    valid = (xr >= 0) & (xr < right.shape[1])
    return (valid & bright_islands(left)[v,u]
            & bright_islands(right)[v,np.clip(xr, 0, right.shape[1]-1)])


def launch_conflicts(grid, ordinary):
    # Only independent preflight evidence can cover isolated optical clutter.
    # A single regular match in the voxel, strong return or sonar hit wins.
    weak = (grid['weak_hits'] > 0) | grid['pending_weak']
    return (grid['hit_count'] > 0) | grid['raw_sonar'] | (weak & ordinary)
