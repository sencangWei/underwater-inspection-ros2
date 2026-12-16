"""Stonefish horizontal fan proxies for four scalar corner ranges."""
from math import radians, isfinite
from xml.etree import ElementTree as ET

# Body forward, starboard, down. Simulation assumptions, not a device model.
MOUNTS = {
    'front_port': (.24, -.20, -30),
    'front_starboard': (.24, .20, 30),
    'aft_port': (-.24, -.20, -150),
    'aft_starboard': (-.24, .20, 150),
}
TOPICS = {key: '/bluerov2/corner_' + key for key in MOUNTS}
MIN_M, MAX_M, FOV_DEG, STEPS = .15, 3., 20, 10


def install(path):
    tree = ET.parse(path)
    robot = tree.find('robot')
    if robot is None or any(s.get('name', '').startswith('corner_') for s in robot.findall('sensor')):
        raise ValueError('expected a robot without corner sensors')
    for key, (x, y, yaw) in MOUNTS.items():
        sensor = ET.SubElement(robot, 'sensor', name='corner_' + key, type='multibeam', rate='10')
        ET.SubElement(sensor, 'specs', fov=str(FOV_DEG), steps=str(STEPS))
        ET.SubElement(sensor, 'range', distance_min=str(MIN_M), distance_max=str(MAX_M))
        ET.SubElement(sensor, 'noise', distance='.01')
        ET.SubElement(sensor, 'origin', xyz=f'{x} {y} 0', rpy=f'0 0 {radians(yaw)}')
        ET.SubElement(sensor, 'link', name='base_link')
        ET.SubElement(sensor, 'ros_publisher', topic=TOPICS[key])
    tree.write(path, encoding='utf-8', xml_declaration=True)


def nearest(msg, key):
    """No beam direction is exposed. Missing returns cannot certify free space."""
    if (msg.header.frame_id != TOPICS[key].lstrip('/') or len(msg.ranges) != STEPS + 1
            or len(msg.intensities) != len(msg.ranges)
            or not abs(msg.range_min - MIN_M) < 1e-5 or not abs(msg.range_max - MAX_M) < 1e-5):
        raise ValueError('unexpected corner scan layout')
    return min((r for r, valid in zip(msg.ranges, msg.intensities)
                if valid == 1 and isfinite(r) and MIN_M <= r < MAX_M), default=None)
