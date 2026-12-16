"""Stop-and-scan B0 diagnostic for two wall directions at both depths.

The four scoring windows only contain a fixed position and small yaw scans.
The far face is repeated immediately after descending in place. Legacy
forward/reverse pass keys are window order within each depth, not motion.
"""

from math import pi, sin

from live_opti_acoustic_box_loop import (
    ENTRY_END_S,
    LOWER_DOWN_M,
    ease,
    entry_reference,
    orbit,
    within_corridor,
)


SETUP_S = 12.
SETTLE_S = 6.
DWELL_S = 10.
TRAVERSE_S = 12.
TRANSFER_S = 14.
TAIL_HOLD_S = 5.
NEAR_DEG = 24.
FAR_DEG = 66.
YAW_DITHER_DEG = 12.
ANGLE = {'near': NEAR_DEG*pi/180., 'far': FAR_DEG*pi/180.}
LEVELS = (('middle', .55), ('lower', LOWER_DOWN_M))
MIDDLE_DEPTH, LOWER_DEPTH = (offset for _, offset in LEVELS)
# The approach is separate from the view moves because it starts on the
# existing entry path rather than on the known safe orbit corridor.
VIEWS = (('middle_forward', 'near', MIDDLE_DEPTH, SETUP_S),
         ('middle_reverse', 'far', MIDDLE_DEPTH, TRAVERSE_S),
         ('lower_forward', 'far', LOWER_DEPTH, TRANSFER_S),
         ('lower_reverse', 'near', LOWER_DEPTH, TRAVERSE_S))
PASSES = {}
FACE_BY_PASS = {}
_previous_end = ENTRY_END_S
for _name, _face, _, _move_s in VIEWS:
    _start = _previous_end + _move_s + SETTLE_S
    _previous_end = _start + DWELL_S
    PASSES[_name] = (_start, _previous_end)
    FACE_BY_PASS[_name] = _face
TASK_SECONDS = _previous_end + TAIL_HOLD_S
RECOVERY_DEADLINE_S = int(TASK_SECONDS + 55.)


def yaw_dither(elapsed):
    """Each five-second fold window contains a full center-turn-center lobe."""
    if not 0. < elapsed < DWELL_S:
        return 0.
    value = sin(2.*pi*elapsed/DWELL_S)
    # Signed square gives zero velocity both at half period and at the endpoints.
    return YAW_DITHER_DEG*pi/180.*value*abs(value)


def reference(anchor, elapsed):
    if elapsed <= ENTRY_END_S:
        return entry_reference(anchor, elapsed)
    previous_end = ENTRY_END_S
    previous_face = None
    previous_depth = MIDDLE_DEPTH
    for name, face, depth, move_s in VIEWS:
        start, end = PASSES[name]
        angle = ANGLE[face]
        if elapsed < previous_end + move_s:
            a = ease((elapsed - previous_end)/move_s)
            if previous_face is None:
                return (1.-a)*entry_reference(anchor, ENTRY_END_S) + a*orbit(anchor, angle, depth)
            return orbit(anchor, (1.-a)*ANGLE[previous_face] + a*angle,
                         (1.-a)*previous_depth + a*depth)
        if elapsed < end:
            pose = orbit(anchor, angle, depth)
            pose[3] += yaw_dither(elapsed - start)
            return pose
        previous_end, previous_face, previous_depth = end, face, depth
    return orbit(anchor, ANGLE[previous_face], previous_depth)
