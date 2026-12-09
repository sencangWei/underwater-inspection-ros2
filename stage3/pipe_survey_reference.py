"""Scripted multi-depth camera survey for the isolated B0 cross-pipe scene."""

from math import cos, pi, sin
import os
from xml.etree import ElementTree as ET

import numpy as np

import contour_multiview_reference as pilot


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


def reference(anchor, elapsed):
    t = float(np.clip(elapsed, 0., TASK_SECONDS))
    i = int(np.clip(np.searchsorted(KNOTS[:,0], t, side='right')-1, 0, len(KNOTS)-2))
    a, b = KNOTS[i:i+2]
    s = .5-.5*cos(pi*(t-a[0])/(b[0]-a[0]))
    x, y, depth, yaw = a[1:]+s*(b[1:]-a[1:])
    c, d = cos(anchor[3]), sin(anchor[3])
    return np.array([anchor[0]+c*x-d*y, anchor[1]+d*x+c*y, anchor[2]+depth, anchor[3]+yaw])


def within_corridor(anchor, pose):
    dx, dy = pose[:2]-anchor[:2]
    c, d = cos(anchor[3]), sin(anchor[3])
    x, y = c*dx+d*dy, -d*dx+c*dy
    depth = pose[2]-anchor[2]
    return (-.40 <= x <= 2.54 and -.87 <= y <= .95 and -.45 <= depth <= 1.64
            and (x <= .93 or 1.00 <= depth))


def main():
    if os.environ.get('STAGE3_CROSS_PIPE_SURVEY') != '1':
        raise SystemExit('use the isolated B0 cross-pipe survey runner')
    pilot.qualified_pilot.CONTACTS += ('pipeline',)
    pilot.reference = reference
    pilot.within_corridor = within_corridor
    pilot.TASK_SECONDS = TASK_SECONDS
    return pilot.main()


if __name__ == '__main__':
    raise SystemExit(main())
