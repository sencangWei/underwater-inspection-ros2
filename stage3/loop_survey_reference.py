"""B0 box-corner revisit using the existing isolated SVIn2 survey pilot."""

from math import cos, pi, sin
import os
import xml.etree.ElementTree as ET

import numpy as np

import contour_survey_reference as survey


# Elapsed seconds, forward, right, relative yaw. The first and last observing
# views match. The intermediate leg looks at the same structure from a new side.
# The corridor stays south-east of the crate, rather than crossing its footprint.
KNOTS = np.array(((0., 0., 0., 0.),
                  (8., .75, -.90, -.89),
                  (11., .75, -.90, -.89),
                  (21., 1.70, -1.02, -1.37),
                  (29., .68, -1.63, -.42),
                  (36., .75, -.90, -.89),
                  (40., .75, -.90, -.89)))
TASK_SECONDS = float(KNOTS[-1, 0])


def add_crate_texture(scene, snapshot):
    """Positive control with fixed visual detail, without a geometry change."""
    from PIL import Image, ImageDraw

    image = Image.new('RGB', (512, 512), (142, 113, 83))
    draw = ImageDraw.Draw(image)
    rng = np.random.default_rng(921)
    for _ in range(260):
        x, y = rng.integers(0, 512, size=2)
        w, h = rng.integers(5, 26, size=2)
        polygon = [(x, y+h//3), (x+w//3, y), (x+w, y+h//5),
                   (x+w*3//4, y+h), (x+w//3, y+h*3//4)]
        draw.polygon(polygon, fill=((58, 46, 39) if rng.integers(0, 2) else (192, 169, 132)))
    texture = snapshot/'crate-wear.png'
    image.save(texture)
    doc = ET.parse(scene)
    look = doc.find("./looks/look[@name='crate_brown']")
    if look is None or 'texture' in look.attrib:
        raise ValueError('expected original smooth crate look')
    look.set('texture', str(texture.resolve()))
    doc.write(scene, encoding='utf-8', xml_declaration=True)


def reference(anchor, elapsed):
    t = float(np.clip(elapsed, 0., TASK_SECONDS))
    i = int(np.clip(np.searchsorted(KNOTS[:, 0], t, side='right') - 1, 0, len(KNOTS) - 2))
    lo, hi = KNOTS[i:i+2]
    u = (t - lo[0]) / (hi[0] - lo[0])
    forward, lateral, yaw = lo[1:] + (.5 - .5 * cos(pi * u)) * (hi[1:] - lo[1:])
    c, s = cos(anchor[3]), sin(anchor[3])
    return np.array([anchor[0] + forward*c - lateral*s, anchor[1] + forward*s + lateral*c,
                     anchor[2], anchor[3] + yaw])


def within_corridor(anchor, pose):
    dx, dy = pose[:2] - anchor[:2]
    c, s = cos(anchor[3]), sin(anchor[3])
    forward, lateral = dx*c + dy*s, -dx*s + dy*c
    return -.35 <= forward <= 2.05 and -1.96 <= lateral <= .35


def main():
    if os.environ.get('STAGE3_LOOP_SURVEY') != '1':
        raise SystemExit('use the isolated B0 live runner with --route crate-revisit')
    survey.reference = reference
    survey.within_corridor = within_corridor
    survey.TASK_SECONDS = TASK_SECONDS
    return survey.main()


if __name__ == '__main__':
    raise SystemExit(main())
