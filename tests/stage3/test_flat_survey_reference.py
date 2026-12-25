from pathlib import Path
import sys
from types import SimpleNamespace

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "stage3"))
import flat_survey_reference as survey


def segment_distance(point, a, b):
    a, b, point = map(np.asarray, (a, b, point))
    delta = b-a
    s = np.clip(np.dot(point-a, delta)/np.dot(delta, delta), 0., 1.)
    return np.linalg.norm(point-a-s*delta)


def test_acquisition_stays_at_one_depth_never_crosses_pillar_and_settles_before_handoff():
    anchor = np.array([0., 0., 2.50, 0.])
    path = np.stack([survey.reference(anchor, t) for t in np.linspace(0., survey.FLAT_SECONDS, 1001)])
    assert np.all(path[:, 2] == anchor[2])
    assert all(survey.within_corridor(anchor, p) for p in path)
    assert np.max(path[:,0]) < 3.7
    for point, radius in [((3.7, 0.), .75), ((6., 2.50), .55)]:
        assert np.min(np.linalg.norm(path[:, :2]-point, axis=1)) > radius+.55
    np.testing.assert_allclose(path[-1, :2], survey.FLAT_HANDOFF_NE)
    np.testing.assert_allclose(survey.reference(anchor, 81.), path[-1])
    assert survey.within_corridor(anchor,[1.74,-.36,2.53,0.])
    assert not survey.within_corridor(anchor,[2.26,-.36,2.53,0.])
    assert not survey.within_corridor(anchor, [3.1, .8, 2.50, 0.])
    assert not survey.within_corridor(anchor, [1.7, .8, 2.99, 0.])


def test_fixed_goal_calls_for_a_real_east_bypass_on_b0_geometry():
    start, goal = survey.FLAT_HANDOFF_NE, survey.FLAT_GOAL_NE
    pillar = (3.7, 0.)
    assert segment_distance(pillar, start, goal) < .75
    route = (start, (2.1, 1.70), (4.60, 1.75), goal)
    for point, radius in [(pillar, .75), ((6., 2.50), .55)]:
        assert all(segment_distance(point, a, b) > radius+.55 for a,b in zip(route,route[1:]))


def test_runner_enables_only_the_fixed_depth_controller_and_preserves_contacts(monkeypatch):
    monkeypatch.setenv('STAGE3_FLAT_SURVEY', '1')
    monkeypatch.setenv('STAGE3_FLAT_MAP_MAX_AGE_MS', '1200')
    monkeypatch.setenv('STAGE3_FLAT_TRACK_SECS', '50')
    for name in ('reference', 'within_corridor', 'TASK_SECONDS'):
        monkeypatch.setattr(survey.pilot, name, getattr(survey.pilot, name))
    monkeypatch.setattr(sys,'path',list(sys.path))
    calls = []
    node = object()
    before = survey.pilot.qualified_pilot.CONTACTS
    shim = SimpleNamespace(attach_controller=lambda *args, **kw: calls.append((args, kw)))
    monkeypatch.setitem(sys.modules, 'online_bay_tracking', shim)

    def run(*, setup_position):
        assert survey.pilot.TASK_SECONDS == survey.FLAT_SECONDS
        assert survey.pilot.reference is survey.reference
        assert survey.pilot.within_corridor is survey.within_corridor
        assert survey.pilot.qualified_pilot.CONTACTS == before
        setup_position(node)
        return 0

    monkeypatch.setattr(survey.pilot, 'main', run)
    assert survey.main() == 0
    assert calls == [((node, 1_200_000_000), dict(timeout_s=50, fixed_depth=True))]


def test_rolling_uses_stationary_start_only(monkeypatch):
    monkeypatch.setenv('STAGE3_FLAT_SURVEY','1')
    monkeypatch.setenv('STAGE3_FLAT_SWEPT','1')
    monkeypatch.setenv('STAGE3_FLAT_TRACK_SECS','30')
    for name in ('reference','within_corridor','TASK_SECONDS'):
        monkeypatch.setattr(survey.pilot,name,getattr(survey.pilot,name))
    monkeypatch.setattr(sys,'path',list(sys.path))
    calls=[]
    monkeypatch.setitem(sys.modules,'online_bay_tracking',
                       SimpleNamespace(attach_controller=lambda *args,**kw: calls.append(kw)))
    def run(*,setup_position):
        anchor=np.array([.2,.1,2.5,.02])
        assert survey.pilot.TASK_SECONDS==survey.ROLLING_START_SETTLE_S
        np.testing.assert_array_equal(survey.pilot.reference(anchor,1.2),anchor)
        setup_position(object())
        return 0
    monkeypatch.setattr(survey.pilot,'main',run)
    assert survey.main()==0
    assert calls==[dict(timeout_s=30,fixed_depth=True,swept=True)]


@pytest.mark.parametrize('trim',[None,[0.,-22.05]])
def test_b1_binds_current_gate_before_controller_attach(monkeypatch,tmp_path,trim):
    for key in ('STAGE3_FLAT_SURVEY','STAGE3_FLAT_SWEPT','STAGE3_FLAT_KNOWN_FIXTURE',
                'STAGE3_FLAT_B1_CURRENT'):
        monkeypatch.setenv(key,'1')
    for name in ('reference','within_corridor','TASK_SECONDS'):
        monkeypatch.setattr(survey.pilot,name,getattr(survey.pilot,name))
    monkeypatch.setattr(survey.pilot.qualified_pilot,'CONTACTS',survey.pilot.qualified_pilot.CONTACTS)
    monkeypatch.setattr(sys,'path',list(sys.path))
    order=[]
    node=SimpleNamespace(args=SimpleNamespace(config=tmp_path))
    if trim is not None:
        import json

        (tmp_path/'b1-planar-trim.json').write_text(json.dumps(dict(case='B1',trim_body_n=trim)))
    monkeypatch.setitem(sys.modules,'b1_current_gate',
                       SimpleNamespace(attach_gate=lambda n, **_: order.append(('gate',n))))
    monkeypatch.setitem(sys.modules,'online_bay_tracking',
                       SimpleNamespace(attach_controller=lambda n,_ns,**kw:order.append(('control',n,kw))))
    monkeypatch.setattr(survey.pilot,'main',lambda *,setup_position:setup_position(node))
    survey.main()
    assert order[0]==('gate',node)
    assert order[1][0:2]==('control',node)
    assert order[1][2]['known_fixture'] and order[1][2]['constant_current']
    assert order[1][2].get('current_trim_body_n')==trim


@pytest.mark.parametrize('name,value', [
    ('STAGE3_FLAT_SURVEY', '0'),
    ('STAGE3_FLAT_MAP_MAX_AGE_MS', '1501'),
    ('STAGE3_FLAT_TRACK_SECS', '4'),
    ('STAGE3_FLAT_TRACK_SECS', 'bad'),
])
def test_ineligible_setup_is_rejected(monkeypatch, name, value):
    for key in ('STAGE3_FLAT_MAP_MAX_AGE_MS', 'STAGE3_FLAT_TRACK_SECS'):
        monkeypatch.delenv(key, raising=False)
    monkeypatch.setenv('STAGE3_FLAT_SURVEY', '1')
    monkeypatch.setenv(name,value)
    with pytest.raises(SystemExit):
        survey.main()
