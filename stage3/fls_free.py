"""Conservative free-space bounds for the B0 Stonefish vertical fan only."""
import numpy as np


# Match the 0.3–6 m sensor layout validated in live_opti_acoustic_cloud.
BINS, BEAMS = 256, 128
MIN_RANGE_M = .3
BIN_M = (6. - MIN_RANGE_M) / BINS
STRONG, SUSPECT = 18, 5
# Three range steps (~6.7 cm) allow a gradual range change across the fan.
NEIGHBOR_BINS = 3
# As for the guarded optical rays, reserve pose and voxel extent separately.
MARGIN_M = .12 + np.sqrt(3.) * .05


def free_ranges(image):
    """Return 128 exclusive radial limits in metres, or zero for no vote.

    The caller must skip the 0.3 m blind zone. These cutoffs apply only to
    traversed space. They do not replace the original FLS endpoints.
    """
    image = np.asarray(image)
    if image.dtype != np.uint8 or image.shape != (BINS, BEAMS):
        raise ValueError('expected a uint8 [256, 128] Stonefish FLS image')

    # The native last row is nearest. A first-bin hit and no hit both give
    # argmax == 0, so explicitly require a detection on each of three beams.
    near_first = image[::-1]
    strong = near_first >= STRONG
    detected = strong.any(axis=0)
    first = strong.argmax(axis=0)
    pair = detected[1:] & detected[:-1] & (np.abs(np.diff(first)) <= NEIGHBOR_BINS)
    supported = pair[:-1] & pair[1:]

    # A closer weak return can only shorten or veto a ray, even if isolated.
    # Every supported beam has a strong bin, hence also a suspect bin.
    earliest = (near_first >= SUSPECT).argmax(axis=0)
    stop = MIN_RANGE_M + earliest[1:-1] * BIN_M - MARGIN_M
    limits = np.zeros(BEAMS, dtype=float)
    limits[1:-1] = np.where(supported & (stop > MIN_RANGE_M), stop, 0.)
    return limits


def projected_free_ends(image, center, rotation, mount, directions):
    limits = free_ranges(image)
    keep = limits > 0
    if not keep.any():
        return np.empty((0, 3))
    return center + rotation.apply(mount.apply(directions[keep] * limits[keep, None]))
