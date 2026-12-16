"""B0 same-face entry scans, aiming at the perpendicular box wall."""
from live_opti_acoustic_entry_overlap import (
    PASSES, TASK_SECONDS, reference_at_wall, within_corridor,
)

# Nominal route-relative NED coordinates, used only as the bench reference.
VIEW_XY = {'entry_a': (.72,-.92), 'entry_b': (.97,-1.05)}
TARGET_XY = (1.60,-2.60)
YAW_DITHER_DEG = 4.


def reference(anchor, elapsed):
    return reference_at_wall(anchor,elapsed,VIEW_XY,TARGET_XY,YAW_DITHER_DEG)
