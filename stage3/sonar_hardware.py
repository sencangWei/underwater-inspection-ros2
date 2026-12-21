"""B0 simulated sonar hardware layouts.

Two profiles are supported:

* ``legacy``: the existing 128-beam / 90 deg vertical fan diagnostic.
* ``echo_omniscan3d``: a forward Sonoptix ECHO 700 kHz-class fan
  (120 deg horizontal x 20 deg vertical, 256 beams, 0.2-30 m, 25 Hz) and a
  Cerulean Omniscan 3D 450 SS dual side-scan unit.  Stonefish has no
  interferometric side-scan sensor, so the Omniscan 3D is represented by two
  90 deg vertical fan FLS sensors sharing one underside-centre mount
  (x=0, y=0, z=0.22 m in base FRD), yawed 45 deg forward-outward on each side
  and tilted 12 deg down.  Their 0.8 deg along-track fan thickness matches the
  datasheet.

Hardware numbers are taken from the public datasheets.  Stonefish's FLS
range-bin count is a simulation choice; recorded manifests document both the
hardware range and the simulated range.
"""

from dataclasses import dataclass, replace
from math import pi
from xml.etree import ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation


FLS_TOPIC = '/bluerov2/optical_acoustic_fls/image'
OMNISCAN3D_TOPICS = ('/bluerov2/omniscan3d/port/image',
                     '/bluerov2/omniscan3d/stbd/image')
PROFILES = ('legacy', 'echo_omniscan3d')
OMNISCAN_DOWN_TILT_DEG = 12.0
OMNISCAN_FORWARD_YAW_DEG = 45.0
# Base FRD (x forward, y right, z down): underside centre, below the hull/ballast.
OMNISCAN_MOUNT_XYZ = (0.0, 0.0, 0.22)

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
                               additive=self.noise_additive))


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


def _legacy(rate_hz=6.0):
    return FlsSpec(
        name='optical_acoustic_fls', topic=FLS_TOPIC, role='forward',
        beams=128, bins=256, horizontal_fov=90., vertical_fov=.8,
        range_min=.3, range_max=6., rate_hz=float(rate_hz),
        xyz=(.24, 0., .04), rpy=(0., -pi / 3., -pi),
        neighbor_bins=3, hardware_range_max_m=6.)


def _omniscan_side_rpy(side):
    # Local FLS: +Z boresight, X is the 90 deg fan spread, Y is the 0.8 deg
    # along-track thickness.  The two fans share an underside-centre mount
    # (base FRD: x forward, y right, z down) and look diagonally forward:
    # port forward-left, starboard forward-right, both 12 deg down.
    if side == 'port':
        lateral = -1.0
    elif side == 'stbd':
        lateral = 1.0
    else:
        raise ValueError('side must be port or stbd')
    yaw = np.deg2rad(OMNISCAN_FORWARD_YAW_DEG)
    tilt = np.deg2rad(OMNISCAN_DOWN_TILT_DEG)
    horizontal = np.array([np.sin(yaw), lateral * np.cos(yaw), 0.0])
    boresight = np.cos(tilt) * horizontal + np.sin(tilt) * np.array([0., 0., 1.])
    boresight /= np.linalg.norm(boresight)
    # Keep the 90 deg fan plane vertical-ish: local +X is the up direction
    # projected orthogonal to the boresight; local +Y is the along-track
    # thickness axis completing a right-handed frame (X x Y = Z = boresight).
    up = np.array([0., 0., -1.])
    x_axis = up - np.dot(up, boresight) * boresight
    x_axis /= np.linalg.norm(x_axis)
    y_axis = np.cross(boresight, x_axis)
    rotation = np.column_stack([x_axis, y_axis, boresight])
    euler = Rotation.from_matrix(rotation).as_euler('xyz')
    return tuple(0. if abs(float(v)) < 1e-12 else float(v) for v in euler)


def _echo_omniscan3d():
    echo = FlsSpec(
        name='optical_acoustic_fls', topic=FLS_TOPIC, role='forward_echo',
        beams=256, bins=256, horizontal_fov=120., vertical_fov=1.,
        range_min=.2, range_max=30., rate_hz=10.,
        xyz=(.24, 0., .04), rpy=(pi / 2., 0., pi / 2.),
        gain=1.1, noise_multiplicative=.01, noise_additive=.005,
        neighbor_bins=2, hardware_range_max_m=30., hardware_vertical_fov_deg=20.,
        hardware_rate_hz=25.)
    omni = []
    for side, topic in zip(('port', 'stbd'), OMNISCAN3D_TOPICS):
        omni.append(FlsSpec(
            name=f'omniscan3d_{side}', topic=topic, role=f'omniscan3d_{side}_side_scan',
            beams=128, bins=256, horizontal_fov=90., vertical_fov=.8,
            range_min=.5, range_max=30., rate_hz=10.,
            xyz=OMNISCAN_MOUNT_XYZ, rpy=_omniscan_side_rpy(side),
            gain=1.1, noise_multiplicative=.01, noise_additive=.005,
            neighbor_bins=2, hardware_range_max_m=150., hardware_rate_hz=20.))
    return SonarLayout('echo_omniscan3d', echo, tuple(omni))


def layout_for(profile='legacy', *, rate_hz=None):
    if profile == 'legacy':
        return SonarLayout('legacy', _legacy(6. if rate_hz is None else rate_hz), ())
    if profile == 'echo_omniscan3d':
        return _echo_omniscan3d()
    raise ValueError(f'unknown sonar profile: {profile}')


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
    """Identify and validate the simulated sonar layout in a snapshot."""
    tree = ET.parse(scene)
    names = {s.get('name'): s for s in tree.findall('.//sensor')}
    fls = names.get('optical_acoustic_fls')
    if fls is None or fls.get('type') != 'fls':
        raise ValueError('missing optical_acoustic_fls')
    # Legacy snapshots may be created at any test rate (4, 6, ... Hz).
    legacy = _legacy(float(fls.get('rate', 6.)))
    omni_present = [s for n, s in names.items() if n.startswith('omniscan3d_')]
    if _sensor_matches(fls, legacy) and not omni_present:
        return layout_for('legacy', rate_hz=float(fls.get('rate')))
    echo = _echo_omniscan3d()
    if not _sensor_matches(fls, echo.fls):
        raise ValueError('FLS geometry does not match legacy or Echo layout')
    for spec in echo.omniscan:
        if not _sensor_matches(names.get(spec.name), spec):
            raise ValueError(f'missing or mismatched simulated sensor: {spec.name}')
    return echo


def mount(spec):
    """Return the stage3_odom mount translation and rotation of one FLS."""
    xyz = np.asarray(spec.xyz, dtype=float)
    angles = np.asarray(spec.rpy, dtype=float)
    if xyz.shape != (3,) or angles.shape != (3,):
        raise ValueError('invalid FLS mount')
    return FLIP.apply(xyz), FLIP * Rotation.from_euler('xyz', angles)
