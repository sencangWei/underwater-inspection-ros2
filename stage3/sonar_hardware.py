"""B0 simulated sonar hardware layouts (Stonefish FLS).

Layout profiles live in ``configs/sensors/<profile>.yaml`` and are loaded via
``b0.adapters.sim_stonefish.sonar_layout_config`` (see
``configs/sensors/echo_omniscan3d.yaml`` and ``configs/sensors/legacy.yaml``).
Editing a mount pose, FOV, range or rate is a YAML change only.

``install`` writes the selected layout into a fresh ``robot.scn``;
``read_layout`` identifies and validates the layout in a recorded snapshot.
"""

from dataclasses import dataclass
from math import pi
from pathlib import Path
import sys
from xml.etree import ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation

_ROOT = Path(__file__).resolve().parents[1]
_SRC = _ROOT / 'src'
if str(_SRC) not in sys.path:
    sys.path.insert(0, str(_SRC))

from b0.adapters.sim_stonefish.sonar_layout_config import load_profile, profile_names

FLS_TOPIC = '/bluerov2/optical_acoustic_fls/image'
OMNISCAN3D_TOPICS = ('/bluerov2/omniscan3d/port/image',
                     '/bluerov2/omniscan3d/stbd/image')
PROFILES = profile_names()

# FLU -> NED-style local stage3: x forward, right/down reversed.
FLIP = Rotation.from_matrix(np.diag((1., -1., -1.)))


@dataclass(frozen=True)
class FlsSpec:
    name: str
    topic: str
    role: str
    beams: int
    bins: int
    horizontal_fov: float
    vertical_fov: float
    range_min: float
    range_max: float
    rate_hz: float
    xyz: tuple
    rpy: tuple
    gain: float = 1.1
    noise_multiplicative: float = .01
    noise_additive: float = .005
    neighbor_bins: int = 3
    hardware_range_max_m: float | None = None
    hardware_vertical_fov_deg: float | None = None
    hardware_rate_hz: float | None = None
    sensor_id: str = ''
    scan_topic: str = ''

    @property
    def frame(self):
        # Stonefish ROS2 publishes <ns>/<sensor name> as the image frame_id.
        return 'bluerov2/' + self.name

    @property
    def mount_xyz(self):
        return tuple(float(v) for v in self.xyz)

    @property
    def mount_rpy(self):
        return tuple(float(v) for v in self.rpy)

    def as_dict(self):
        return dict(name=self.name, topic=self.topic, role=self.role,
                    beams=self.beams, bins=self.bins,
                    horizontal_fov_deg=self.horizontal_fov,
                    vertical_fov_deg=self.vertical_fov,
                    range_min_m=self.range_min, range_max_m=self.range_max,
                    hardware_range_max_m=self.hardware_range_max_m,
                    hardware_vertical_fov_deg=self.hardware_vertical_fov_deg,
                    hardware_rate_hz=self.hardware_rate_hz,
                    rate_hz=self.rate_hz, xyz_base_frd_m=list(self.xyz),
                    rpy_base_frd_deg=[round(v * 180. / pi, 6) for v in self.rpy],
                    gain=self.gain,
                    noise=dict(multiplicative=self.noise_multiplicative,
                               additive=self.noise_additive),
                    sensor_id=self.sensor_id, scan_topic=self.scan_topic)


@dataclass(frozen=True)
class SonarLayout:
    profile: str
    fls: FlsSpec
    omniscan: tuple

    @property
    def sensors(self):
        return (self.fls,) + tuple(self.omniscan)

    @property
    def recording_topics(self):
        return tuple(spec.topic for spec in self.sensors)

    def as_dict(self):
        return dict(profile=self.profile,
                    sensors=[spec.as_dict() for spec in self.sensors],
                    note='Stonefish FLS is an acoustic range/intensity fan; '
                         'Omniscan 3D dual side-scan is approximated by two vertical fans. '
                         'Echo uses a 1 deg simulation elevation thickness (20 deg hardware), 256 range bins and a '
                         '10 Hz simulation update cap (25 Hz Echo / 20 Hz Omniscan hardware) to keep the '
                         'Stonefish GPU pipeline and stereo camera real-time.')


def layout_for(profile='legacy', *, rate_hz=None):
    data = load_profile(profile, rate_hz=rate_hz)
    specs = tuple(FlsSpec(**spec) for spec in data['sensors'])
    return SonarLayout(data['profile'], specs[0], specs[1:])


def profile_capabilities(profile):
    """Return the boolean capability map declared by a YAML layout profile."""
    return dict(load_profile(profile)['capabilities'])


def _format(value):
    value = float(value)
    if value == 0.:
        return '0'
    return f'{value:.12g}'


def _xyz_text(values):
    return ' '.join(_format(v) for v in values)


def _add_sensor(robot, spec):
    sensor = ET.SubElement(robot, 'sensor', name=spec.name, type='fls',
                           rate=_format(spec.rate_hz))
    ET.SubElement(sensor, 'specs', beams=str(spec.beams), bins=str(spec.bins),
                  horizontal_fov=_format(spec.horizontal_fov),
                  vertical_fov=_format(spec.vertical_fov))
    ET.SubElement(sensor, 'settings', range_min=_format(spec.range_min),
                  range_max=_format(spec.range_max), gain=_format(spec.gain))
    ET.SubElement(sensor, 'noise', multiplicative=_format(spec.noise_multiplicative),
                  additive=_format(spec.noise_additive))
    ET.SubElement(sensor, 'origin', xyz=_xyz_text(spec.xyz), rpy=_xyz_text(spec.rpy))
    ET.SubElement(sensor, 'link', name='base_link')
    ET.SubElement(sensor, 'ros_publisher', topic=spec.topic.removesuffix('/image'))


def install(scene, profile='legacy', *, rate_hz=None):
    """Install the selected simulated sonar layout into a fresh robot.scn."""
    layout = layout_for(profile, rate_hz=rate_hz)
    tree = ET.parse(scene)
    robot = tree.find('./robot')
    if robot is None:
        raise ValueError('expected a robot element')
    existing = {s.get('name') for s in robot.findall('sensor')}
    wanted = {spec.name for spec in layout.sensors}
    if existing & wanted:
        raise ValueError('expected an unmodified B0 robot sensor configuration')
    for sensor in list(robot.findall('sensor')):
        if sensor.get('type') in ('msis', 'dvl', 'usbl'):
            robot.remove(sensor)
    for spec in layout.sensors:
        _add_sensor(robot, spec)
    tree.write(scene, encoding='utf-8', xml_declaration=True)
    return layout


def _parse_floats(text):
    return np.fromstring(text, sep=' ')


def _sensor_matches(element, spec):
    if element is None or element.get('type') != 'fls':
        return False
    specs, settings, noise, origin = (element.find(k) for k in
                                      ('specs', 'settings', 'noise', 'origin'))
    link, pub = element.find('link'), element.find('ros_publisher')
    if any(x is None for x in (specs, settings, noise, origin, link, pub)):
        return False
    try:
        if (int(specs.get('beams')), int(specs.get('bins'))) != (spec.beams, spec.bins):
            return False
        for key, expected in (('horizontal_fov', spec.horizontal_fov),
                              ('vertical_fov', spec.vertical_fov)):
            if not np.isclose(float(specs.get(key)), expected, atol=1e-6):
                return False
        for key, expected in (('range_min', spec.range_min), ('range_max', spec.range_max)):
            if not np.isclose(float(settings.get(key)), expected, atol=1e-6):
                return False
        if not np.isclose(float(element.get('rate')), spec.rate_hz, atol=1e-6):
            return False
        if not np.allclose(_parse_floats(origin.get('xyz')), spec.xyz, atol=1e-6):
            return False
        if not np.allclose(_parse_floats(origin.get('rpy')), spec.rpy, atol=1e-6):
            return False
        if link.get('name') != 'base_link':
            return False
        if pub.get('topic') != spec.topic.removesuffix('/image'):
            return False
    except (TypeError, ValueError):
        return False
    return True


def read_layout(scene):
    """Identify and validate the simulated sonar layout in a snapshot.

    Every YAML profile in ``configs/sensors`` is a candidate, so a new layout
    is recognised without changing this code.
    """
    tree = ET.parse(scene)
    sensors = tree.findall('.//sensor')
    names = {s.get('name'): s for s in sensors}
    fls = names.get('optical_acoustic_fls')
    if fls is None or fls.get('type') != 'fls':
        raise ValueError('missing optical_acoustic_fls')
    rate = float(fls.get('rate', 6.))
    fls_count = sum(s.get('type') == 'fls' for s in sensors)
    matches = []
    for profile in PROFILES:
        data = load_profile(profile)
        # Profiles with allow_any_rate accept diagnostic snapshot rates.
        layout = (layout_for(profile, rate_hz=rate) if data['allow_any_rate']
                  else layout_for(profile))
        if fls_count != len(layout.sensors) or not _sensor_matches(fls, layout.fls):
            continue
        if all(_sensor_matches(names.get(spec.name), spec) for spec in layout.omniscan):
            matches.append(layout)
    if len(matches) != 1:
        raise ValueError('FLS geometry does not match a unique sonar layout profile: '
                         + ', '.join(PROFILES))
    return matches[0]


def mount(spec):
    """Return the stage3_odom mount translation and rotation of one FLS."""
    xyz = np.asarray(spec.xyz, dtype=float)
    angles = np.asarray(spec.rpy, dtype=float)
    if xyz.shape != (3,) or angles.shape != (3,):
        raise ValueError('invalid FLS mount')
    return FLIP.apply(xyz), FLIP * Rotation.from_euler('xyz', angles)
