"""Fixed-heading B0 frontal range for the 145 Stonefish vertical FLS mounting."""

import numpy as np
from scipy.spatial.transform import Rotation

if __package__:
    from .dwb_shadow.face_track import face_range
    from .live_opti_acoustic_cloud import BEAMS, BINS, DIRECTIONS, MAX_RANGE, MIN_PEAK, MIN_RANGE
else:
    from dwb_shadow.face_track import face_range
    from live_opti_acoustic_cloud import BEAMS, BINS, DIRECTIONS, MAX_RANGE, MIN_PEAK, MIN_RANGE


# robot.scn sensor +Z is 30 degrees below horizontal in the FRD body frame.
_BODY_RAYS = Rotation.from_euler('xyz', (0., -np.pi / 3, -np.pi)).apply(DIRECTIONS)
_COLUMNS = np.arange(BEAMS)
_RANGE_M = MIN_RANGE + (BINS - .5 - np.arange(BINS)) * (MAX_RANGE - MIN_RANGE) / BINS


def measure(image: np.ndarray) -> float | None:
    """Return forward distance from the sonar origin in metres, excluding lever arm.

    Only for a level vehicle facing a single static surface. The caller must gate
    heading, temporal association and vehicle motion before using the result.
    """
    if image.shape != (BINS, BEAMS) or image.dtype != np.uint8:
        raise ValueError('expected a 256x128 mono8 Stonefish FLS image')
    peak = image.argmax(axis=0)
    valid = image[peak, _COLUMNS] >= MIN_PEAK
    points = _BODY_RAYS[valid] * _RANGE_M[peak[valid], None]
    return face_range({'xyz': points, 'center': np.zeros(3)})
