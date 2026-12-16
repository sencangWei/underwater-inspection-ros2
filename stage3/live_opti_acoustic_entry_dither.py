"""B0 entry prefix with only a bounded yaw excitation added to its reference."""
from math import cos, pi, radians, sin

from live_opti_acoustic_two_face_revisit import reference as base_reference, within_corridor


TASK_SECONDS = 49.
DITHER_AMPLITUDE_DEG = 10.
DITHER_PERIOD_S = 5.
DITHER_START_S = 8.
DITHER_FULL_START_S = 10.
DITHER_FULL_END_S = 30.
DITHER_END_S = 32.


def yaw_dither(elapsed):
    if not DITHER_START_S < elapsed < DITHER_END_S:
        return 0.
    taper = min(1.,
                (elapsed-DITHER_START_S)/(DITHER_FULL_START_S-DITHER_START_S),
                (DITHER_END_S-elapsed)/(DITHER_END_S-DITHER_FULL_END_S))
    envelope = .5-.5*cos(pi*taper)
    phase = 2.*pi*(elapsed-DITHER_FULL_START_S)/DITHER_PERIOD_S
    return envelope*radians(DITHER_AMPLITUDE_DEG)*sin(phase)


def reference(anchor, elapsed):
    pose = base_reference(anchor, elapsed)
    if DITHER_START_S < elapsed < DITHER_END_S:
        pose[3] += yaw_dither(elapsed)
    return pose
