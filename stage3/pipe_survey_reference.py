"""Scripted multi-depth camera survey for the isolated B0 cross-pipe scene."""

from math import cos, pi, sin
import os
from pathlib import Path
import re
import sys
from xml.etree import ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation

import contour_multiview_reference as pilot
from pipe_functional_bay import BAY_CONTACT, BAY_ENTRY_COVERAGE_KNOTS, BAY_KNOTS, BAY_OBSERVED_START_KNOTS


PIPE_CENTER_NED = (-3.55, 0., 2.40)
TASK_SECONDS = 66.
KNOTS = np.array((
    (0., 0., 0., 0., 0.),
    (8., .22, -.44, -.12, .11),
    (16., .30, .42, -.12, -.10),
    (28., .30, .38, 1.14, -.13),
    (37., .44, -.38, 1.19, .17),
    (43., .70, -.32, 1.19, .09),
    (55., 1.63, .21, 1.23, -.13),
    (61., 2.17, .24, 1.23, .03),
    (TASK_SECONDS, 2.17, .24, 1.23, .03),
))
EARLY_KNOTS = np.array((
    (0., 0., 0., 0., 0.),
    (8., 0., -.15, .60, .08),
    (16., .10, .20, 1.17, -.15),
    (23., .46, -.25, 1.21, .15),
    (30., 1.10, -.15, 1.21, .12),
    (39., 1.92, .18, 1.24, -.15),
    # Leave depth reserve at the far station for the unchanged unpowered tail.
    (44., 2.17, .22, 1.46, .05),
))
EARLY_SECONDS = float(EARLY_KNOTS[-1,0])
TIMING_SECONDS = 25.
# Two upstream looks before approaching, then a slow turn and a second
# displaced look from the far side. All are in the same estimator epoch.
REVISIT_KNOTS = np.array((
    (0., 0., 0., 0., 0.),
    (8., -.78, -.24, 0., .08),
    (14., -.76, .24, .10, -.16),
    (26., .22, .24, 1.22, -.10),
    (34., 1.00, -.14, 1.24, .12),
    (46., 2.16, .24, 1.44, -.10),
    (61., 2.16, .23, 1.46, -2.97),
    (67., 2.15, -.20, 1.46, -3.07),
    (70., 2.15, -.20, 1.46, -3.07),
))
REVISIT_SECONDS = float(REVISIT_KNOTS[-1,0])
# Near-reciprocal viewing puts the forward camera behind the far query point.
# Step sideways instead to see the lower goal and pipe center in the same view.
OBLIQUE_KNOTS = np.vstack((REVISIT_KNOTS[:5],(
    (45., 2.10, .34, 1.24, -.10),
    (56., 2.22, 1.45, 1.24, -1.72),
    (62., 2.27, 1.72, 1.23, -1.89),
    (68., 2.26, 1.60, 1.47, -1.75),
)))
OBLIQUE_SECONDS = float(OBLIQUE_KNOTS[-1,0])

# Measure the route before crossing. Look forward toward the existing pillar
# and seafloor beyond the tube instead of turning back into untextured water.
# Hold three lower stations with separated stereo rays, all upstream of x=.93.
STATION_KNOTS = np.array((
    (0., 0., 0., 0., 0.),
    (6., -.50, 0., 0., 0.),
    (9., -.50, 0., 0., 0.),
    (19., -.48, -.26, 1.11, .10),
    (22., -.48, -.26, 1.11, .10),
    (29., .16, .30, 1.24, -.11),
    (32., .16, .30, 1.24, -.11),
    (39., .54, -.02, 1.45, .01),
    (42., .54, -.02, 1.45, .01),
))
STATION_SECONDS = float(STATION_KNOTS[-1,0])

# The middle views are above the lower corridor and look down through it
# toward the existing seafloor. Retain a low forward view of the far pillar.
FLOOR_LOOK_DEG = 18.
FLOOR_KNOTS = np.array((
    (0., 0., 0., 0., 0.),
    (6., -.52, -.20, 0., .02),
    (9., -.52, -.20, 0., .02),
    (20., .43, -.20, .66, .13),
    (23., .43, -.20, .66, .13),
    (30., .47, .35, .74, -.24),
    (33., .47, .35, .74, -.24),
    (40., .55, -.01, 1.45, .02),
    (42., .55, -.01, 1.45, .02),
))


def install_floor_look_rig(robot, estimator):
    """Repoint both simulated sensors and update their matched IMU extrinsics."""
    tree = ET.parse(robot)
    config = Path(estimator).read_text()
    fields = tuple(re.finditer(r'T_SC: \[([^]]+)\]', config))
    if len(fields) != 2:
        raise ValueError('expected two original camera-to-IMU transforms')
    turn = Rotation.from_euler('y', -FLOOR_LOOK_DEG, degrees=True)
    for side, field in reversed(tuple(zip(('left','right'), fields))):
        origin = tree.find(f'.//sensor[@name="camera_{side}"]/origin')
        matrix = np.array(list(map(float, field[1].split(',')))).reshape(4,4)
        mount = Rotation.from_euler('xyz', tuple(map(float, origin.attrib['rpy'].split())))
        xyz = tuple(map(float, origin.attrib['xyz'].split()))
        if not (np.allclose(matrix[:3,:3],mount.as_matrix(),atol=1e-8)
                and np.allclose(matrix[:3,3],xyz,atol=1e-8)
                and np.allclose(matrix[3],(0,0,0,1),atol=1e-8)):
            raise ValueError('captured mount and original camera extrinsics differ')
        new_mount = turn * mount
        origin.set('rpy',' '.join(format(k,'.14g') for k in new_mount.as_euler('xyz')))
        matrix[:3,:3] = new_mount.as_matrix()
        numbers = ', '.join(format(k,'.14g') for k in matrix.ravel())
        config = config[:field.start(1)]+numbers+config[field.end(1):]
    tree.write(robot,encoding='utf-8',xml_declaration=True)
    Path(estimator).write_text(config)


def install_fixture(world):
    tree = ET.parse(world)
    root = tree.getroot()
    pipe = root.find("static[@name='pipeline'][@type='cylinder']")
    contact = root.find("contact[@name='collision_pillar_main']")
    if pipe is None or contact is None or pipe.find('dimensions').get('radius') != '0.22':
        raise ValueError('expected Phase 1 cylinder and contact specification')
    transform = pipe.find('world_transform')
    transform.set('xyz', ' '.join(map(str, PIPE_CENTER_NED)))
    transform.set('rpy', '1.57079632679 0.0 0.0')
    changed = ET.fromstring(ET.tostring(contact))
    changed.set('name', 'collision_pipeline')
    changed.find('second_body').set('name', 'pipeline')
    changed.find('ros_publisher').set('topic', '/inspection/contact/pipeline')
    root.append(changed)
    tree.write(world, encoding='utf-8', xml_declaration=True)


def reference(anchor, elapsed, knots=KNOTS):
    t = float(np.clip(elapsed, 0., knots[-1,0]))
    i = int(np.clip(np.searchsorted(knots[:,0], t, side='right')-1, 0, len(knots)-2))
    a, b = knots[i:i+2]
    s = .5-.5*cos(pi*(t-a[0])/(b[0]-a[0]))
    x, y, depth, yaw = a[1:]+s*(b[1:]-a[1:])
    c, d = cos(anchor[3]), sin(anchor[3])
    return np.array([anchor[0]+c*x-d*y, anchor[1]+d*x+c*y, anchor[2]+depth, anchor[3]+yaw])


def within_corridor(anchor, pose, *, upstream=False, oblique=False):
    dx, dy = pose[:2]-anchor[:2]
    c, d = cos(anchor[3]), sin(anchor[3])
    x, y = c*dx+d*dy, -d*dx+c*dy
    depth = pose[2]-anchor[2]
    # The independent upstream station is outside the default survey box.
    # The forward bound and minimum crossing depth stay identical.
    side_max = 2.0 if oblique and x>=1.85 and depth>=1.00 else .95
    return ((-1.12 if upstream else -.40) <= x <= 2.54 and -.87 <= y <= side_max and -.45 <= depth <= 1.64
            and (x <= .93 or 1.00 <= depth))


def main():
    if os.environ.get('STAGE3_CROSS_PIPE_SURVEY') != '1':
        raise SystemExit('use the isolated B0 cross-pipe survey runner')
    pilot.qualified_pilot.CONTACTS += ('pipeline',)
    early = os.environ.get('STAGE3_CROSS_PIPE_EARLY') == '1'
    revisit = os.environ.get('STAGE3_CROSS_PIPE_REVISIT') == '1'
    oblique = os.environ.get('STAGE3_CROSS_PIPE_OBLIQUE') == '1'
    timing = os.environ.get('STAGE3_CROSS_PIPE_TIMING') == '1'
    stations = os.environ.get('STAGE3_CROSS_PIPE_STATIONS') == '1'
    floor_look = os.environ.get('STAGE3_CROSS_PIPE_FLOOR_LOOK') == '1'
    functional_bay = os.environ.get('STAGE3_CROSS_PIPE_FUNCTIONAL_BAY') == '1'
    observed_start = os.environ.get('STAGE3_CROSS_PIPE_OBSERVED_START') == '1'
    approach_brake = os.environ.get('STAGE3_CROSS_PIPE_APPROACH_BRAKE') == '1'
    entry_coverage = os.environ.get('STAGE3_CROSS_PIPE_ENTRY_COVERAGE') == '1'
    tracking_map_ms = int(os.environ.get('STAGE3_CROSS_PIPE_TRACKING_MAP_MS') or '0')
    tracking_s = int(os.environ.get('STAGE3_CROSS_PIPE_TRACKING_SECONDS') or '0')
    realtime_tracking = os.environ.get('STAGE3_CROSS_PIPE_REALTIME_TRACK') == '1'
    if observed_start and not functional_bay:
        raise SystemExit('observed-start approach requires the functional bay')
    if approach_brake and not observed_start:
        raise SystemExit('approach brake requires the observed-start approach')
    if entry_coverage and not approach_brake:
        raise SystemExit('entry coverage requires the guarded observed-start approach')
    if (tracking_map_ms or tracking_s) and (not approach_brake or not 1<=tracking_map_ms<=1500
                                           or not 5<=tracking_s<=30):
        raise SystemExit('tracking requires the guarded approach and a bounded map age')
    if functional_bay:
        pilot.qualified_pilot.CONTACTS += (BAY_CONTACT,)
    if sum((early,revisit,oblique,timing,stations,floor_look,functional_bay))>1:
        raise SystemExit('choose a single cross-pipe route')
    knots = (BAY_ENTRY_COVERAGE_KNOTS if entry_coverage else
             BAY_OBSERVED_START_KNOTS if observed_start else BAY_KNOTS if functional_bay else
             FLOOR_KNOTS if floor_look else STATION_KNOTS if stations else
             OBLIQUE_KNOTS if oblique else REVISIT_KNOTS if revisit else
             EARLY_KNOTS if early or timing else KNOTS)
    pilot.reference = lambda anchor, elapsed: reference(anchor, elapsed, knots)
    pilot.within_corridor = lambda anchor, pose: within_corridor(
        anchor, pose, upstream=revisit or oblique or stations or floor_look or functional_bay, oblique=oblique)
    pilot.TASK_SECONDS = TIMING_SECONDS if timing else float(knots[-1,0])
    if realtime_tracking:
        if not (tracking_map_ms and tracking_s):
            raise SystemExit('original-rate trials require the guarded tracking handoff')
        from math import ceil
        from types import ModuleType
        from live_opti_acoustic_survey_reference import survey_pilot_source

        original = pilot.qualified_pilot.PHASE2 / 'pilot.py'
        adapter = ModuleType('pilot')
        adapter.__file__ = str(original)
        # This survey outlasts the 45 s short bench profile. Only the
        # task-wide deadline follows the new itinerary. The individual loss,
        # state age, recovery handshake and actuation guards stay in the pilot.
        task_deadline = ceil(pilot.TASK_SECONDS + 20.)
        exec(compile(survey_pilot_source(original.read_text(), task_deadline), str(original), 'exec'),
             adapter.__dict__)
        sys.modules['pilot'] = adapter
    if approach_brake:
        from bay_approach_brake import attach_approach_brake

        def configure(node):
            attach_approach_brake(node)
            if tracking_map_ms:
                sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'stage4'))
                from online_bay_tracking import attach_controller

                attach_controller(node,tracking_map_ms*1_000_000,timeout_s=tracking_s,
                                  depth_pi=os.environ.get('STAGE3_B0_DEPTH_PI')=='1',
                                  velocity_xy=os.environ.get('STAGE3_B0_VELOCITY_XY')=='1',
                                  relative_depth=os.environ.get('STAGE3_B0_RELATIVE_DEPTH')=='1',
                                  hold_trim=os.environ.get('STAGE3_B0_HOLD_TRIM')=='1')
        return pilot.main(setup_position=configure)
    return pilot.main()


if __name__ == '__main__':
    raise SystemExit(main())
