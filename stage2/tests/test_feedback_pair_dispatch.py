"""Test ROS callback dispatch without starting an executor or DDS graph."""

import json
from pathlib import Path
import sys

import pytest

pytest.importorskip('rclpy')

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
import feedback_contract_node as node
from test_feedback_contract import BASE, MS, WALL, native, press, ready, status


class Collector(list):
    publish = list.append


class RouterHarness:
    on_odom = node.FeedbackNode.on_odom
    on_status = node.FeedbackNode.on_status
    maybe_dispatch_pair = node.FeedbackNode.maybe_dispatch_pair
    publish_snapshot = node.FeedbackNode.publish_snapshot

    def __init__(self, enabled=True):
        self.contract = ready()
        self.contract.observe_pressure(press(),WALL)
        self.selection = 'svin2'
        self.dispatch_on_pair = enabled
        self.last_pair_dispatch = None
        self.applied_odom = self.applied_pressure = None
        self.ambiguous = set()
        self.odom, self.status, self.depth = Collector(), Collector(), Collector()
        self.to_svin2 = None
        self.trace = []

    def report(self, event, **status):
        self.trace.append(dict(event=event, **status))

    def odom_input(self, tick=BASE):
        self.on_odom(node.ros_odom(native(tick)))

    def quality_input(self, tick=BASE, *, valid=True):
        self.on_status(node.String(data=json.dumps(status(tick, valid=valid))))


@pytest.fixture(autouse=True)
def fixed_monotonic(monkeypatch):
    monkeypatch.setattr(node,'monotonic_ns',lambda:WALL)


@pytest.mark.parametrize('first', ('odom_input','quality_input'))
def test_dispatches_exact_pair_on_either_arrival_order(first):
    route = RouterHarness()
    second = 'quality_input' if first=='odom_input' else 'odom_input'
    getattr(route,first)()
    assert not route.odom and not route.trace
    getattr(route,second)()
    assert [r['snapshot_dispatch'] for r in route.trace] == ['source_pair']
    assert route.trace[0]['source_ns'] == route.trace[0]['output_ns'] == BASE
    assert node.stamp_ns(route.odom[0].header.stamp) == BASE
    assert not route.depth
    getattr(route,first)()
    getattr(route,second)()
    route.publish_snapshot()
    assert len(route.odom) == 1
    assert len(route.depth) == 1
    assert [r['snapshot_dispatch'] for r in route.trace] == ['source_pair','periodic']


def test_late_pair_cannot_skip_newer_invalid_state():
    route = RouterHarness()
    route.odom_input()
    route.quality_input(valid=False)
    route.odom_input(BASE-10*MS)
    route.quality_input(BASE-10*MS)
    assert len(route.trace)==1
    result = route.trace[0]
    assert (result['source_ns'],result['reason'],result['horizontal_valid']) == (
        BASE,'estimator_reported_invalid',False)
    assert not route.odom


def test_future_pair_defers_and_stale_pair_never_has_odometry():
    future = BASE+10*MS
    stale = BASE-260*MS
    route = RouterHarness()
    route.odom_input(future)
    route.quality_input(future)
    assert not route.trace
    route.odom_input(stale)
    route.quality_input(stale)
    assert route.trace[-1]['reason']=='stale_source_stamp'
    assert not route.odom
    route.contract.observe_clock(future,WALL)
    route.publish_snapshot()
    assert route.trace[-1]['source_ns']==future
    assert route.trace[-1]['snapshot_dispatch']=='periodic'
    assert node.stamp_ns(route.odom[0].header.stamp)==future


def test_epoch_change_does_not_reuse_old_pair_or_suppress_new_same_stamp():
    route = RouterHarness()
    assert not route.contract.observe_provider('odometry',b'first')
    route.odom_input()
    route.quality_input()
    old_epoch = route.trace[-1]['clock_map_id']
    assert route.contract.observe_provider('odometry',b'second')
    for index in range(3):
        route.contract.observe_clock(BASE+(index-2)*10*MS,WALL+(index-2)*10*MS)
    route.contract.observe_pressure(press(),WALL)
    route.odom_input()
    assert len(route.odom)==1
    route.quality_input()
    assert len(route.odom)==2
    assert route.trace[-1]['clock_map_id']!=old_epoch
    assert node.stamp_ns(route.odom[-1].header.stamp)==BASE


@pytest.mark.parametrize('enabled,ambiguous', [(False,set()),(True,{'clock'})])
def test_disabled_or_ambiguous_clock_preserves_periodic_dispatch(enabled, ambiguous):
    route = RouterHarness(enabled)
    route.ambiguous = ambiguous
    route.odom_input()
    route.quality_input()
    assert not route.trace
    route.ambiguous.clear()
    route.publish_snapshot()
    assert len(route.odom)==1
    assert route.trace[-1].get('snapshot_dispatch')==('periodic' if enabled else None)


@pytest.mark.parametrize('extra', [
    ('--feedback-source','fusion'),
    ('--feedback-source','svin2','--source-status-optional'),
    ('--feedback-source','truth','--truth-comparison'),
])
def test_cli_disallows_event_dispatch_without_svin2_exact_status(monkeypatch,extra):
    monkeypatch.setenv('ROS_LOCALHOST_ONLY','1')
    monkeypatch.setenv('ROS_DOMAIN_ID','213')
    monkeypatch.setattr(sys,'argv',['router','--trace','trace.jsonl','--dispatch-on-pair',*extra])
    with pytest.raises(SystemExit,match='2'):
        node.parse_args()


def test_pair_dispatch_accepts_only_opt_in_known_b1_fiducial_topics(monkeypatch):
    monkeypatch.setenv('ROS_LOCALHOST_ONLY','1')
    monkeypatch.setenv('ROS_DOMAIN_ID','213')
    argv=['router','--trace','trace.jsonl','--dispatch-on-pair','--feedback-source','fusion',
          '--fusion-odom','/stage3/b1_fiducial/odometry','--fusion-status','/stage3/b1_fiducial/quality']
    monkeypatch.setattr(sys,'argv',argv)
    monkeypatch.delenv('STAGE3_B1_FIDUCIAL_AID',raising=False)
    with pytest.raises(SystemExit,match='2'):
        node.parse_args()
    monkeypatch.setenv('STAGE3_B1_FIDUCIAL_AID','1')
    assert node.parse_args().dispatch_on_pair


def test_motion_gate_rejection_reaches_controller_and_pressure_stays_live():
    route = RouterHarness()
    route.contract = ready(svin2_motion_guard='1',allow_status_covariance=True)
    route.contract.observe_pressure(press(),WALL)
    for i in range(2):
        tick = BASE+i*100*MS
        route.contract.observe_clock(tick,WALL)
        sample = native(tick,position=(.05*i,0.,0.),linear_velocity=(0.,0.,0.),
                        pose_covariance=(0.,)*36,twist_covariance=(0.,)*36)
        cov = [1.e-6 if k%7==0 else 0. for k in range(36)]
        quality = status(tick,pose_covariance=cov,twist_covariance=cov,covariance_source='native')
        route.on_odom(node.ros_odom(sample))
        route.on_status(node.String(data=json.dumps(quality)))
    assert len(route.odom)==1
    state = json.loads(route.status[-1].data)
    assert state['source_ns']==BASE+100*MS
    assert state['svin2_motion_guard']=='rejected'
    assert not state['odometry_published'] and not state['horizontal_valid']
    route.publish_snapshot()
    assert len(route.depth)==1 and len(route.odom)==1
