"""B0 entry prefix with two settled, displaced scans of the same planned face."""
from math import atan2, pi, radians, sin

from live_opti_acoustic_box_loop import in_anchor_frame
from live_opti_acoustic_two_face_revisit import (
    RECOVERY_DEADLINE_S, reference as base_reference, within_corridor,
)


TASK_SECONDS = 49.
A_ARRIVAL_S = 9.
B_ARRIVAL_S = 23.
RETURN_END_S = 45.
PASSES = {'entry_a': (11., 20.), 'entry_b': (24., 31.)}
VIEW_XY = {'entry_a': (.72, -.92), 'entry_b': (.80, -1.15)}
# Nominal B0 route coordinates only; do not read a scene pose or truth topic.
# Aim inside the y+ face far enough to keep both yaw lobes on that face.
TARGET_XY = (1.99, -2.05)
YAW_DITHER_DEG = 9.


def _ease(t):
    """Integrate cosine speed ramps with a flat middle and zero endpoint speed."""
    ramp = .2
    if t < ramp:
        return (t-ramp/pi*sin(pi*t/ramp))/(2.*(1.-ramp))
    if t > 1.-ramp:
        return 1.-_ease(1.-t)
    return (t-.5*ramp)/(1.-ramp)


def _blend(start, stop, fraction):
    weight = _ease(fraction)
    return (1.-weight)*start + weight*stop


def _view(anchor, name, views, target):
    x, y = views[name]
    aim = target[name] if isinstance(target,dict) else target
    yaw = atan2(aim[1]-y, aim[0]-x)
    return in_anchor_frame(anchor, (x, y, 0., yaw))


def _scan(pose, elapsed, start, end, amplitude):
    if start < elapsed < end:
        wave = sin(2.*pi*(elapsed-start)/(end-start))
        pose[3] += radians(amplitude)*wave*abs(wave)
    return pose


def reference_at_wall(anchor, elapsed, views, target, amplitude):
    elapsed = max(0., elapsed)
    a_start, a_end = PASSES['entry_a']
    b_start, b_end = PASSES['entry_b']
    a = _view(anchor, 'entry_a', views, target)
    b = _view(anchor, 'entry_b', views, target)
    if elapsed < A_ARRIVAL_S:
        return _blend(base_reference(anchor, 0.), a, elapsed/A_ARRIVAL_S)
    if elapsed <= a_end:
        return _scan(a, elapsed, a_start, a_end, amplitude)
    if elapsed < B_ARRIVAL_S:
        return _blend(a, b, (elapsed-a_end)/(B_ARRIVAL_S-a_end))
    if elapsed <= b_end:
        return _scan(b, elapsed, b_start, b_end, amplitude)
    near = base_reference(anchor, TASK_SECONDS)
    if elapsed < RETURN_END_S:
        return _blend(b, near, (elapsed-b_end)/(RETURN_END_S-b_end))
    return near


def reference(anchor, elapsed):
    return reference_at_wall(anchor, elapsed, VIEW_XY, TARGET_XY, YAW_DITHER_DEG)
