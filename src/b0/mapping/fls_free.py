"""Conservative free-space bounds for B0 Stonefish FLS fans."""
import numpy as np


# Legacy 0.3–6 m sensor layout validated in live_opti_acoustic_cloud.
BINS, BEAMS = 256, 128
MIN_RANGE_M = .3
MAX_RANGE_M = 6.
BIN_M = (MAX_RANGE_M - MIN_RANGE_M) / BINS
STRONG, SUSPECT = 18, 5
# Three legacy range steps (~6.7 cm) allow a gradual range change across the fan.
NEIGHBOR_BINS = 3
# As for the guarded optical rays, reserve pose and voxel extent separately.
MARGIN_M = .12 + np.sqrt(3.) * .05


def free_ranges(image, *, shape=(BINS, BEAMS), min_range=MIN_RANGE_M,
                max_range=MAX_RANGE_M, strong=STRONG, suspect=SUSPECT,
                neighbor_bins=NEIGHBOR_BINS, margin=MARGIN_M):
    """Return exclusive radial limits in metres per beam, or zero for no vote.

    The caller must skip the sensor blind zone. These cutoffs apply only to
    traversed space. They do not replace the original FLS endpoints.
    """
    image = np.asarray(image)
    if image.dtype != np.uint8 or image.shape != tuple(shape):
        raise ValueError(f'expected a uint8 {tuple(shape)} Stonefish FLS image')
    if not (0. <= min_range < max_range):
        raise ValueError('invalid FLS range limits')
    bins, beams = shape
    bin_m = (max_range - min_range) / bins

    # The native last row is nearest. A first-bin hit and no hit both give
    # argmax == 0, so explicitly require a detection on each of three beams.
    near_first = image[::-1]
    strong_hit = near_first >= strong
    detected = strong_hit.any(axis=0)
    first = strong_hit.argmax(axis=0)
    pair = detected[1:] & detected[:-1] & (np.abs(np.diff(first)) <= neighbor_bins)
    supported = pair[:-1] & pair[1:]

    # A closer weak return can only shorten or veto a ray, even if isolated.
    # Every supported beam has a strong bin, hence also a suspect bin.
    earliest = (near_first >= suspect).argmax(axis=0)
    stop = min_range + earliest[1:-1] * bin_m - margin
    limits = np.zeros(beams, dtype=float)
    limits[1:-1] = np.where(supported & (stop > min_range), stop, 0.)
    return limits


def projected_free_ends(image, center, rotation, mount, directions, *, limit_m=None, **kwargs):
    # Decode at the native bin scale before limiting the usable distance.
    limits = free_ranges(image, **kwargs)
    if limit_m is not None:
        limits = np.minimum(limits, limit_m)
    keep = limits > 0
    if not keep.any():
        return np.empty((0, 3))
    return center + rotation.apply(mount.apply(directions[keep] * limits[keep, None]))


__all__ = ["BEAMS", "BINS", "BIN_M", "MARGIN_M", "MAX_RANGE_M", "MIN_RANGE_M", "NEIGHBOR_BINS", "STRONG", "SUSPECT", "free_ranges", "projected_free_ends"]
