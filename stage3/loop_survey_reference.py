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
# The first trial overshot its return laterally and saw few repeatable
# features. Retain the same outer envelope and return via the same final
# approach as the outbound observation, with both observation dwells longer.
# Complete under the qualified pilot's 45 s recovery ceiling without changing it.
STABLE_KNOTS = np.array(((0., 0., 0., 0.),
                        (6., .47, -.60, -.89),
                        (10.5, .75, -1.02, -.89),
                        (14.5, .75, -1.02, -.89),
                        (21., 1.64, -1.02, -1.32),
                        (28.5, .68, -1.45, -.42),
                        (34.5, .47, -.60, -.89),
                        (39., .75, -1.02, -.89),
                        (43., .75, -1.02, -.89)))
# Positive-control variant. Spend 2 s less on the first hold and 3.5 s
# more on the return hold, preserving all moving segment durations.
EARLY_RETURN_KNOTS = STABLE_KNOTS.copy()
EARLY_RETURN_KNOTS[3:-1, 0] -= 2.
EARLY_RETURN_KNOTS[-1, 0] = 44.5
LOOP_ROUTES = {
    'crate-revisit': KNOTS,
    'crate-revisit-stable': STABLE_KNOTS,
    'crate-revisit-early-return': EARLY_RETURN_KNOTS,
}


def add_crate_texture(scene, snapshot):
    """Give each vertical crate face its own fixed texture.

    A Stonefish box maps one texture identically onto every face, so the same
    pattern on all sides lets visual odometry match features of one crate face
    onto another around the corner (and drift).  Each vertical face is covered
    by a 4 mm overlay with its own texture; the collision geometry only grows
    by 2 mm.
    """
    from PIL import Image, ImageDraw

    def face_image(seed, face_w, face_h, theme):
        """Aspect-correct multi-scale high-contrast texture for one crate face.

        Large blocks keep contrast at grazing views, dense small blocks give
        enough corners up close; every face also gets its own big disc+band.
        """
        rng = np.random.default_rng(seed)
        w = 512
        h = max(128, int(round(w * face_h / face_w)))
        base = theme['base']
        image = Image.new('RGB', (w, h), base)
        draw = ImageDraw.Draw(image)
        for _ in range(260):
            x = int(rng.integers(0, w))
            y = int(rng.integers(0, h))
            bw = int(rng.integers(24, 90))
            bh = int(rng.integers(24, 90))
            color = theme['dark'] if rng.integers(0, 2) else theme['light']
            draw.rectangle([x, y, min(w - 1, x + bw), min(h - 1, y + bh)], fill=color)
        for _ in range(2200):
            x = int(rng.integers(0, w))
            y = int(rng.integers(0, h))
            bw = int(rng.integers(4, 14))
            bh = int(rng.integers(4, 14))
            color = theme['dark'] if rng.integers(0, 2) else theme['light']
            draw.rectangle([x, y, min(w - 1, x + bw), min(h - 1, y + bh)], fill=color)
        # per-face landmark: one large dark disc and one full-width band
        cx = int(rng.integers(w // 5, 4 * w // 5))
        cy = int(rng.integers(h // 6, 5 * h // 6))
        r = int(rng.integers(w // 8, w // 4))
        draw.ellipse([cx - r, cy - r, cx + r, cy + r], fill=theme['dark'])
        band = int(rng.integers(h // 8, h - h // 8))
        half = int(theme['band'])
        draw.rectangle([0, band - half, w, band + half], fill=theme['band_color'])
        return image

    doc = ET.parse(scene)
    root = doc.getroot()
    crate = root.find("./static[@name='storage_crate']")
    if crate is None:
        raise ValueError('expected storage_crate in scene')
    look = root.find("./looks/look[@name='crate_brown']")
    if look is None or 'texture' in look.attrib:
        raise ValueError('expected original smooth crate look')
    looks = root.find('./looks')
    dims = [float(v) for v in crate.find('dimensions').get('xyz').split()]
    transform = crate.find('world_transform')
    xyz = [float(v) for v in transform.get('xyz').split()] if transform is not None else [0.0, 0.0, 0.0]
    rpy_text = transform.get('rpy', '0 0 0') if transform is not None else '0 0 0'
    if any(abs(float(v)) > 1e-9 for v in rpy_text.split()):
        raise ValueError('expected axis aligned storage crate')
    faces = (
        ('east', (xyz[0] + dims[0] / 2, xyz[1], xyz[2]), (0.004, dims[1], dims[2]),
         11, {'base': (205, 208, 200), 'dark': (28, 32, 34), 'light': (238, 238, 232),
              'band': 10, 'band_color': (26, 30, 32)}),
        ('west', (xyz[0] - dims[0] / 2, xyz[1], xyz[2]), (0.004, dims[1], dims[2]),
         23, {'base': (188, 196, 190), 'dark': (25, 30, 32), 'light': (232, 234, 228),
              'band': 18, 'band_color': (250, 250, 245)}),
        ('north', (xyz[0], xyz[1] + dims[1] / 2, xyz[2]), (dims[0], 0.004, dims[2]),
         37, {'base': (212, 210, 196), 'dark': (22, 26, 30), 'light': (242, 240, 230),
              'band': 8, 'band_color': (250, 250, 245)}),
        ('south', (xyz[0], xyz[1] - dims[1] / 2, xyz[2]), (dims[0], 0.004, dims[2]),
         53, {'base': (196, 200, 192), 'dark': (26, 30, 34), 'light': (236, 236, 228),
              'band': 14, 'band_color': (26, 30, 32)}),
    )
    index = list(root).index(crate)
    for offset, (name, center, size, seed, theme) in enumerate(faces, 1):
        if name in ('east', 'west'):
            face_w, face_h = dims[1], dims[2]
        else:
            face_w, face_h = dims[0], dims[2]
        texture = snapshot / f'crate-face-{name}.png'
        face_image(seed, face_w, face_h, theme).save(texture)
        look_name = f'crate_face_{name}'
        ET.SubElement(looks, 'look', {
            'name': look_name, 'rgb': '1 1 1', 'roughness': '0.85',
            'texture': str(texture.resolve())})
        decal = ET.Element('static', {'name': f'crate_face_{name}', 'type': 'box'})
        ET.SubElement(decal, 'dimensions', {'xyz': ' '.join(f'{v:g}' for v in size)})
        ET.SubElement(decal, 'material', {'name': 'Concrete'})
        # Each face has its own image. The default box UVs sample a 3x3 atlas.
        ET.SubElement(decal, 'look', {'name': look_name, 'uv_mode': '1'})
        ET.SubElement(decal, 'world_transform', {
            'xyz': ' '.join(f'{v:g}' for v in center), 'rpy': '0 0 0'})
        root.insert(index + offset, decal)
    pad = root.find("./static[@name='home_pad']")
    if pad is not None and pad.find('world_transform') is not None:
        pdims = [float(v) for v in pad.find('dimensions').get('xyz').split()]
        pxyz = [float(v) for v in pad.find('world_transform').get('xyz').split()]
        top_z = pxyz[2] - pdims[2] / 2
        theme = {'base': (205, 208, 200), 'dark': (24, 28, 30),
                 'light': (242, 242, 236), 'band': 10, 'band_color': (24, 28, 30)}
        texture = snapshot / 'pad-top.png'
        face_image(61, pdims[0], pdims[1], theme).save(texture)
        ET.SubElement(looks, 'look', {
            'name': 'pad_top', 'rgb': '1 1 1', 'roughness': '0.7',
            'texture': str(texture.resolve())})
        decal = ET.Element('static', {'name': 'home_pad_top', 'type': 'box'})
        ET.SubElement(decal, 'dimensions', {'xyz': f'{pdims[0]:g} {pdims[1]:g} 0.004'})
        ET.SubElement(decal, 'material', {'name': 'Concrete'})
        ET.SubElement(decal, 'look', {'name': 'pad_top'})
        ET.SubElement(decal, 'world_transform', {
            'xyz': f'{pxyz[0]:g} {pxyz[1]:g} {top_z:g}', 'rpy': '0 0 0'})
        root.insert(list(root).index(pad) + 1, decal)

    pipe = root.find("./static[@name='pipeline']")
    if pipe is not None and pipe.find('world_transform') is not None:
        dims_el = pipe.find('dimensions')
        radius = float(dims_el.get('radius'))
        height = float(dims_el.get('height'))
        skin = ET.Element('static', {'name': 'pipeline_skin', 'type': 'cylinder'})
        ET.SubElement(skin, 'dimensions', {
            'radius': f'{radius + 0.002:g}', 'height': f'{height:g}'})
        ET.SubElement(skin, 'material', {'name': 'Concrete'})
        ET.SubElement(skin, 'look', {'name': 'rust_pipe'})
        ET.SubElement(skin, 'world_transform', dict(pipe.find('world_transform').attrib))
        root.insert(list(root).index(pipe) + 1, skin)

    for name, seed, face_w_index in (('panel_frame', 71, 1), ('inspection_panel', 83, 1)):
        obj = root.find(f"./static[@name='{name}']")
        if obj is None or obj.find('world_transform') is None:
            continue
        odims = [float(v) for v in obj.find('dimensions').get('xyz').split()]
        oxyz = [float(v) for v in obj.find('world_transform').get('xyz').split()]
        theme = {'base': (196, 200, 192), 'dark': (24, 28, 30), 'light': (240, 240, 234),
                 'band': 8, 'band_color': (24, 28, 30)}
        texture = snapshot / f'{name}-front.png'
        face_image(seed, odims[face_w_index], odims[2], theme).save(texture)
        look_name = f'{name}_front'
        ET.SubElement(looks, 'look', {
            'name': look_name, 'rgb': '1 1 1', 'roughness': '0.7',
            'texture': str(texture.resolve())})
        decal = ET.Element('static', {'name': f'{name}_front', 'type': 'box'})
        ET.SubElement(decal, 'dimensions', {
            'xyz': f'0.004 {odims[1]:g} {odims[2]:g}'})
        ET.SubElement(decal, 'material', {'name': 'Concrete'})
        ET.SubElement(decal, 'look', {'name': look_name})
        ET.SubElement(decal, 'world_transform', {
            'xyz': f'{oxyz[0] - odims[0] / 2:g} {oxyz[1]:g} {oxyz[2]:g}', 'rpy': '0 0 0'})
        root.insert(list(root).index(obj) + 1, decal)

    doc.write(scene, encoding='utf-8', xml_declaration=True)


def reference(anchor, elapsed, knots=KNOTS):
    t = float(np.clip(elapsed, 0., knots[-1, 0]))
    i = int(np.clip(np.searchsorted(knots[:, 0], t, side='right') - 1, 0, len(knots) - 2))
    lo, hi = knots[i:i+2]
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
    mode = os.environ.get('STAGE3_LOOP_ROUTE', 'crate-revisit')
    if mode not in LOOP_ROUTES:
        raise SystemExit('invalid B0 loop survey route')
    knots = LOOP_ROUTES[mode]
    survey.reference = lambda anchor, elapsed: reference(anchor, elapsed, knots)
    survey.within_corridor = within_corridor
    survey.TASK_SECONDS = float(knots[-1, 0])
    return survey.main()


if __name__ == '__main__':
    raise SystemExit(main())
