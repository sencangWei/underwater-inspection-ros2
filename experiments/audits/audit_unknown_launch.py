"""Offline fixed-centre visibility bound for the B0 no-prior launch check."""
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation

root = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(root/'src'), str(root/'stage3')]
import sonar_hardware
from b0.mapping.sonar_cloud import fan_directions


def blind_radii(scene):
    # Rectified forward stereo. Even give it the entire half-space past the lens.
    left = ET.parse(scene).find(".//sensor[@name='camera_left']/origin")
    axis = Rotation.from_euler('xyz', np.fromstring(left.get('rpy'), sep=' ')).apply([0,0,1])
    if not np.allclose(axis, [1,0,0]):
        raise ValueError('expected forward camera')
    forward = np.fromstring(left.get('xyz'), sep=' ')[0]
    radii = {'stereo': (forward, forward)}
    for spec in sonar_hardware.read_layout(str(scene)).sensors:
        origin, mount = sonar_hardware.mount(spec)
        rays = mount.apply(fan_directions(spec.beams, spec.horizontal_fov))
        # Minimum distance to each infinite ray after its blind interval.
        # Heading changes preserve horizontal radius; any rotation preserves 3-D radius.
        def radius(dim):
            d, p = rays[:, :dim], origin[:dim]
            a = np.sum(d*d, axis=1)
            t = np.divide(-d@p, a, out=np.zeros_like(a), where=a>0)
            t = np.maximum(t, max(.30, spec.range_min))
            return np.linalg.norm(p + d*t[:,None], axis=1).min()
        radii[spec.name] = radius(2), radius(3)
    return radii


if __name__ == '__main__':
    radii = blind_radii(Path(sys.argv[1]))
    print('minimum horizontal and spatial free-ray distances in metres', radii)
    # Nominal launch at a grid vertex. Only count completely hidden voxels.
    step = .1
    offsets = np.indices((19,)*3).reshape(3,-1).T - 9
    required = offsets[np.linalg.norm(offsets*step, axis=1) <= .55+.10+np.sqrt(3)*step]
    furthest = (np.abs(required+.5)+.5)*step
    for dim, limit in enumerate(np.min(list(radii.values()), axis=0), 2):
        unseen = np.linalg.norm(furthest[:, :dim], axis=1) < limit
        print('dimension', dim, 'blind radius', limit, 'at least', unseen.sum(), 'of', len(required))
