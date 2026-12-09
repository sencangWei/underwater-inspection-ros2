"""Raw short-range MSIS beam grid for the isolated mechanical cadence fixture."""

import math
import numpy as np


MIN_M = .75
MAX_M = 8.5
# Stonefish Camera rounds the range image height to an even number. Request
# the measured grid explicitly rather than accepting arbitrary sample counts.
BINS = 202
PING_HZ = 46.


def short_rows(original, messages):
    detector = original.POLICY["native_detector"]
    step = original.POLICY["scan"]["step_deg"]
    expected = np.linspace(MAX_M, MIN_M, BINS)
    output, last = [], 0
    for beam in messages:
        stamp = original.tick(beam.header.stamp)
        angle = beam.angle_min
        if (stamp <= last or beam.header.frame_id != "bluerov2/msis" or not math.isfinite(angle)
                or angle != beam.angle_max or beam.angle_increment != 0 or beam.time_increment != 0):
            raise ValueError("Invalid or nonmonotonic short-range single-beam header")
        deg = math.degrees(angle)
        index = round(deg/step)
        if not -200 <= index <= 199 or abs(index*step-deg) > 1e-4:
            raise ValueError("short-range beam is outside the native angle grid")
        ranges, intensity = np.asarray(beam.ranges), np.asarray(beam.intensities)
        peak = None
        status = "invalid_native_beam"
        if (ranges.shape == expected.shape == intensity.shape
                and np.allclose(ranges, expected, rtol=0, atol=3e-6)
                and np.isfinite(intensity).all() and np.all(intensity == np.floor(intensity))
                and np.all((intensity >= 0) & (intensity <= 255))):
            active = np.flatnonzero((ranges <= detector["near_limit_m"]) &
                                    (intensity >= detector["threshold_u8"]))
            groups = [g for g in np.split(active, np.flatnonzero(np.diff(active) != 1)+1)
                      if g.size >= detector["minimum_active_run"]]
            if not groups:
                status = "no_supported_near_peak"
            elif len(groups) > 1:
                status = "multiple_supported_peaks"
            else:
                group, = groups
                if (group[0] == 0 or group[-1] == intensity.size-1
                        or ranges[group[0]-1] > detector["near_limit_m"]):
                    status = "peak_cluster_clipped"
                else:
                    maxima = group[intensity[group] == intensity[group].max()]
                    if len(maxima) == 1:
                        peak, status = int(maxima[0]), "accepted_candidate_only"
                    else:
                        status = "peak_maximum_tied"
        output.append(dict(stamp_ns=stamp, bearing_bin=index, angle_rad=angle, status=status,
                           range_bin=peak, range_m=None if peak is None else float(ranges[peak])))
        last = stamp
    return output
