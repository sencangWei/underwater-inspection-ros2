"""Read the rectified Stonefish rig from the exact run's scene snapshot."""

from dataclasses import dataclass
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation


@dataclass(frozen=True)
class Mount:
    position: tuple[float, float, float]
    rotation: Rotation


def read_stereo_rig(scene):
    root = ET.parse(scene)
    mounts = {}
    for side in ('left', 'right'):
        sensor = root.find(f'.//sensor[@name="camera_{side}"]')
        if sensor is None or sensor.get('type') != 'camera' or sensor.find('link').get('name') != 'base_link':
            raise ValueError(f'missing robot-mounted camera_{side}')
        origin = sensor.find('origin')
        xyz = tuple(map(float, origin.attrib['xyz'].split()))
        rpy = tuple(map(float, origin.attrib['rpy'].split()))
        if len(xyz) != 3 or not np.isfinite(xyz).all():
            raise ValueError('invalid stereo mount position')
        mounts[side] = Mount(xyz, Rotation.from_euler('xyz', rpy))
    left, right = mounts['left'], mounts['right']
    relative = left.rotation.inv() * right.rotation
    xyz = left.rotation.inv().apply(np.subtract(right.position, left.position))
    if relative.magnitude() > 1e-7 or xyz[0] <= 0 or np.linalg.norm(xyz[1:]) > 1e-7:
        raise ValueError('snapshot is not a parallel optical-X stereo pair')
    return mounts, float(xyz[0])


def rectified_projection(info, side, baseline):
    """Repair only zero right Tx for an already rectified simulation stream."""
    p, k, r = tuple(info.p), tuple(info.k), tuple(info.r)
    if (side not in ('left', 'right') or not np.isfinite(baseline) or baseline <= 0 or
            info.width <= 0 or info.height <= 0 or info.distortion_model != 'plumb_bob' or
            not np.isfinite((*p, *k, *r, *info.d)).all() or
            not np.allclose(info.d, 0, atol=1e-8) or not np.allclose(r, np.eye(3).ravel(), atol=1e-8) or
            p[0] <= 0 or p[5] <= 0 or not np.allclose(p[8:], (0, 0, 1, 0), atol=1e-8) or
            not np.allclose(np.array(p).reshape(3, 4)[:, :3].ravel(), k, atol=1e-8) or abs(p[7]) > 1e-8):
        raise ValueError('expected already rectified Stonefish CameraInfo')
    tx = -p[0] * baseline if side == 'right' else 0.
    if not (np.isclose(p[3], 0, atol=1e-8) or np.isclose(p[3], tx, atol=1e-8)):
        raise ValueError('camera projection conflicts with recorded mount')
    return p[:3] + (tx,) + p[4:]


def cloud_interval_ns(run):
    """Shared by the asynchronous stereo writer and the ordered live reader."""
    return 500_000_000 if (run/'config_snapshot/b0_stereo_2hz').is_file() else 1_000_000_000
