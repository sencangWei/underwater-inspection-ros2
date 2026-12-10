"""Latch the canonical B1 flow before the supported survey pilot may release."""

from pathlib import Path
from xml.etree import ElementTree as ET

import yaml


SOURCE_CONFIG = Path(__file__).resolve().parents[1]/'stage1/config/B1.yaml'
REQUEST_TOPIC = '/stage1/current/velocity'
APPLIED_TOPIC = '/stage1_sim/current_velocity_applied'
EXPECTED_NED_MPS = (0., .30, 0.)
WEAK_DEMO_NED_MPS = (0., .05, 0.)
WEAK_DEMO_MARKER = 'b1-weak-demo.yaml'
ACK_TIMEOUT_NS = 1_000_000_000
RETRY_NS = 200_000_000


def create_weak_demo_snapshot(directory):
    validate_snapshot(directory)
    scene_path = directory/'world.scn'
    scene = ET.parse(scene_path)
    scene.find('environment/ocean/current/velocity').set('xyz', '0 0.05 0')
    scene.write(scene_path, encoding='utf-8', xml_declaration=True)
    path = directory/'condition.yaml'
    condition = yaml.safe_load(path.read_text())
    condition['current']['ned_mps'] = list(WEAK_DEMO_NED_MPS)
    path.write_text(yaml.safe_dump(condition, sort_keys=False))
    with (directory/WEAK_DEMO_MARKER).open('x') as marker:
        yaml.safe_dump({'profile':'clear_weak_constant_flow_demo_not_canonical_B1',
                        'ned_mps':list(WEAK_DEMO_NED_MPS)}, marker)
    validate_snapshot(directory, allow_weak_demo=True)


def validate_snapshot(directory, source=SOURCE_CONFIG, *, allow_weak_demo=False):
    canonical = yaml.safe_load(source.read_text())
    snapshot = yaml.safe_load((directory/'condition.yaml').read_text())
    marker = directory/WEAK_DEMO_MARKER
    expected = EXPECTED_NED_MPS
    if marker.is_file():
        if not allow_weak_demo or yaml.safe_load(marker.read_text()) != {
                'profile':'clear_weak_constant_flow_demo_not_canonical_B1', 'ned_mps':list(WEAK_DEMO_NED_MPS)}:
            raise ValueError('weak-current demo must be explicitly requested and identified')
        expected = WEAK_DEMO_NED_MPS
    for condition, speed in ((canonical,EXPECTED_NED_MPS),(snapshot,expected)):
        if (condition.get('case') != 'B1' or condition.get('jerlov') != .10 or
                condition.get('current') != {'profile':'uniform','ned_mps':list(speed)}):
            raise ValueError('B1 snapshot must use canonical clear water and its declared uniform current')
    scene = ET.parse(directory/'world.scn').getroot()
    ocean = scene.find('environment/ocean')
    fields = [] if ocean is None else ocean.findall('current')
    water = None if ocean is None else ocean.find('water')
    if water is None or float(water.get('jerlov','nan')) != .10:
        raise ValueError('rendered B1 must use the canonical clear optical profile')
    if len(fields) != 1 or fields[0].get('type') != 'uniform':
        raise ValueError('B1 requires exactly one uniform current in the rendered scene')
    velocity = fields[0].find('velocity')
    sub = fields[0].find('ros_subscriber')
    if (velocity is None or tuple(map(float,velocity.get('xyz','').split())) != expected
            or sub is None or sub.get('velocity') != REQUEST_TOPIC):
        raise ValueError('rendered B1 current differs from the physics handoff contract')
    return expected


class ConfirmedCurrentEnable:
    """Retain resume readiness only after the enable service and physics-applied ack."""

    def __init__(self, node, send, connected, expected=EXPECTED_NED_MPS):
        self.node = node
        self.send = send
        self.connected = connected
        if expected not in (EXPECTED_NED_MPS,WEAK_DEMO_NED_MPS):
            raise ValueError('unqualified fixed current')
        self.expected = expected
        self.future = None
        self.enabled_ns = None
        self.request_ns = None
        self.applied_ns = None

    def done(self):
        if not self.future.done():
            return False
        if not self.future.result().success:
            self.node.abort('b1_current_enable_rejected')
            return False
        if self.applied_ns is not None:
            return True
        now = self.node.tick
        if self.enabled_ns is None:
            self.enabled_ns = now
            self.node.report('b1_current_enabled')
        if now-self.enabled_ns > ACK_TIMEOUT_NS:
            self.node.abort('b1_current_apply_timeout')
        elif self.connected() and (self.request_ns is None or now-self.request_ns >= RETRY_NS):
            self.request_ns = now
            self.send(self.expected)
            self.node.report('b1_current_requested',velocity_ned_mps=list(self.expected))
        return False

    def result(self):
        return self.future.result()

    def receive(self, vector):
        if self.request_ns is None:
            return
        if tuple(vector) != self.expected:
            self.node.abort('b1_current_vector_mismatch',velocity_ned_mps=list(vector))
        elif self.applied_ns is None:
            self.applied_ns = self.node.tick
            self.node.report('b1_current_applied',velocity_ned_mps=list(vector),
                             request_source_ns=self.request_ns)


class CurrentService:
    def __init__(self, client, gate):
        self.client=client
        self.gate=gate

    def service_is_ready(self):
        return self.client.service_is_ready()

    def call_async(self, request):
        self.gate.future=self.client.call_async(request)
        return self.gate


def attach_gate(node, *, allow_weak_demo=False):
    from geometry_msgs.msg import Vector3

    publisher = node.create_publisher(Vector3,REQUEST_TOPIC,10)

    def connected():
        # A recorder subscription on its own is not a physics consumer.
        return (publisher.get_subscription_count()>1 and
                all(any(e.node_name=='rosbag2_recorder' for e in node.get_subscriptions_info_by_topic(topic))
                    for topic in (REQUEST_TOPIC,APPLIED_TOPIC)))

    expected = validate_snapshot(node.args.config, allow_weak_demo=allow_weak_demo)
    gate = ConfirmedCurrentEnable(node, lambda v: publisher.publish(Vector3(x=v[0],y=v[1],z=v[2])),
                                  connected, expected)
    node.create_subscription(Vector3, APPLIED_TOPIC, lambda m: gate.receive((m.x,m.y,m.z)), 10)
    node.currents = CurrentService(node.currents, gate)
