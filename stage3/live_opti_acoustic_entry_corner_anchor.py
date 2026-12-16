"""Early two-face B0 prefix, pre-aimed at the first wall at release."""

from math import atan2
from xml.etree import ElementTree as ET

import numpy as np

from live_opti_acoustic_box_loop import in_anchor_frame
from live_opti_acoustic_entry_overlap import TASK_SECONDS, RETURN_END_S, _blend, _scan
from live_opti_acoustic_two_face_revisit import reference as original_reference
from live_opti_acoustic_two_face_revisit import within_corridor as original_corridor


STATION_A = (0., 0.)
STATION_B = (.24, -.18)
X_PATCH = (1.60, -2.38)
Y_PATCH = (1.91, -2.05)
SEED_YAW = atan2(X_PATCH[1], X_PATCH[0])
DITHER_DEG = 3.
PASSES = {'x_reference': (1., 7.), 'y_reference': (9., 15.),
          'y_query': (20., 24.), 'x_query': (26., 31.)}
PAIR_KEYS = (('x_reference', 'x_query'), ('y_reference', 'y_query'))


def install_seed_heading(path):
    """Change only the isolated capture's initial vehicle attitude."""
    scene = ET.parse(path)
    match = [include for include in scene.findall('include')
             if include.find("./arg[@name='vehicle_name'][@value='bluerov2']") is not None]
    if len(match) != 1:
        raise ValueError('expected exactly one isolated B0 vehicle include')
    rpy = match[0].find("./arg[@name='rpy']")
    if rpy is None or [float(v) for v in rpy.attrib['value'].split()] != [0., 0., 0.]:
        raise ValueError('unexpected B0 spawn attitude')
    rpy.set('value', f'0 0 {SEED_YAW:.17g}')
    scene.write(path, encoding='utf-8', xml_declaration=True)


def nominal_anchor(anchor):
    # Rotate mission coordinates back by the declared experiment heading.
    # No simulator truth or wall geometry is read by the pilot or fitter.
    result = np.array(anchor, dtype=float, copy=True)
    result[3] -= SEED_YAW
    return result


def within_corridor(anchor, pose):
    return original_corridor(nominal_anchor(anchor), pose)


def reference(anchor, elapsed):
    t = max(0., elapsed)
    datum = nominal_anchor(anchor)
    views = ((STATION_A, X_PATCH), (STATION_A, Y_PATCH),
             (STATION_B, Y_PATCH), (STATION_B, X_PATCH))
    previous = np.array(anchor, copy=True)
    previous_end = 0.
    for (start, end), ((x, y), aim) in zip(PASSES.values(), views):
        pose = in_anchor_frame(datum, (x, y, 0., atan2(aim[1]-y, aim[0]-x)))
        if t < start:
            return _blend(previous, pose, (t-previous_end)/(start-previous_end))
        if t <= end:
            return _scan(pose, t, start, end, DITHER_DEG)
        previous, previous_end = pose, end
    terminal = original_reference(datum, TASK_SECONDS)
    if t < RETURN_END_S:
        return _blend(previous, terminal, (t-previous_end)/(RETURN_END_S-previous_end))
    return terminal
