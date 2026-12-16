"""Aims the first cross-wall view toward the demonstrated B-return footprint."""
from live_opti_acoustic_entry_overlap import reference_at_wall
from live_opti_acoustic_entry_overlap_x import PASSES, TASK_SECONDS, VIEW_XY, YAW_DITHER_DEG, within_corridor

# Nominal mission coordinates, with A aim adjusted based on original sonar
# footprint diagnostics. Neither a scene lookup nor a constraint measurement.
TARGET_BY_VIEW = {'entry_a':(1.60,-2.30),'entry_b':(1.60,-2.60)}


def reference(anchor,elapsed):
    return reference_at_wall(anchor,elapsed,VIEW_XY,TARGET_BY_VIEW,YAW_DITHER_DEG)
