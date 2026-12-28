import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "stage3"))
from probability_map import ProbabilityMap
from probability_stream import events

EMPTY = np.empty((0, 3))
START = np.array([.05, .05, .05])
END = np.array([[2.55, .05, .05]])


def small():
    return ProbabilityMap((0, 0, 0), (30, 3, 3))


def test_blind_and_far_limits_and_deduplication():
    m = small()
    m.observe(1, 'a', START, EMPTY, END.repeat(20, axis=0), sonar=True)
    assert np.array_equal(np.flatnonzero(m.odds.reshape(m.shape)[:, 0, 0]), np.arange(3, 26))
    assert np.array_equal(np.flatnonzero(m.near.reshape(m.shape)[:, 0, 0]), np.arange(3, 16))
    assert m.odds.min() == -1
    assert np.array_equal(np.flatnonzero(m.snapshot()[:,0,0] == 0), np.arange(3,16))
    m.observe(900000001, 'a', START, EMPTY, END, sonar=True)
    assert np.array_equal(np.flatnonzero(m.snapshot()[:,0,0] == 0), np.arange(3,16))


def test_blocker_stops_ray_and_reserves_margin():
    m = small()
    wall = np.array([[1.35, .05, .05]])
    m.observe(1, 'a', START, wall, END, sonar=True)
    m.observe(2, 'a', START, wall, END, sonar=True)
    m.observe(900000001, 'a', START+[.2, 0, 0], EMPTY, END, sonar=False)
    assert not m.odds.reshape(m.shape)[14:, 0, 0].any()
    state = m.snapshot()[:, 0, 0]
    assert np.array_equal(np.flatnonzero(state == 0), np.arange(3, 10))
    assert state[13] == 1
    assert np.all(state[10:13] == -1)


def test_order_and_epoch():
    m = small()
    m.observe(1, 'a', START, EMPTY, EMPTY, sonar=True)
    m.observe(1, 'a', START, EMPTY, EMPTY, sonar=False)
    for t, epoch in [(1, 'a'), (2, 'b')]:
        with pytest.raises(ValueError):
            m.observe(t, epoch, START, EMPTY, EMPTY, sonar=True)


def test_prior_join(tmp_path):
    folder = tmp_path/'fls_cloud'
    stereo = tmp_path/'stereo_cloud'
    folder.mkdir()
    stereo.mkdir()
    (folder/'status.json').write_text('{"latest": 5}')
    (folder/'sweep_shadow.jsonl').write_text('{"stamp": 4, "shift": [1,2]}\n')
    (folder/'4.npz').touch()
    for t in (2, 4, 6):
        (stereo/f'{t}.npz').touch()
    rows = list(events(tmp_path, False))
    assert [r[:2] for r in rows] == [(2, 1), (4, 0), (4, 1)]
    assert np.array_equal(rows[0][-1], [0, 0, 0])
    assert np.array_equal(rows[-1][-1], [1, 2, 0])


def test_isolated_or_diagonal_free_cells_stay_unknown():
    from probability_map import connected_free
    mask = np.zeros((4, 4, 4), bool)
    mask[0, 0, 0] = mask[1, 1, 1] = mask[1, 2, 1] = True
    keep = connected_free(mask)
    assert not keep[0, 0, 0] and keep.sum() == 2


def test_isolated_sonar_hit_can_be_rebutted_without_clearing_its_shadow_early():
    m = small()
    isolated = np.array([[.85, .05, .05]])
    m.observe(1, 'a', START, isolated, END, sonar=True)
    assert m.snapshot()[8, 0, 0] == -1
    for i in range(1, 3):
        m.observe(i*10**9, 'a', START, EMPTY, END, sonar=False)
        assert not m.odds.reshape(m.shape)[9:].any()
    for i in range(3, 6):
        m.observe(i*10**9, 'a', START+[.2*(i%2), 0, 0], EMPTY, END, sonar=False)
    assert m.sonar.reshape(m.shape)[8, 0, 0]
    assert np.all(m.snapshot()[8:12, 0, 0] == 0)
    m.observe(6*10**9, 'a', START, isolated, EMPTY, sonar=True)
    assert m.snapshot()[8, 0, 0] != 0


def test_distant_evidence_needs_both_sources():
    m = small()
    for i in range(1, 6):
        m.observe(i*10**9, 'a', START+[.2*(i%2), 0, 0], EMPTY, END, sonar=False)
    assert m.snapshot()[23, 0, 0] == -1
    m.observe(6*10**9, 'a', START, EMPTY, END, sonar=True)
    assert m.snapshot()[23, 0, 0] == 0


def test_stereo_patch_rejects_isolated_and_range_outlier():
    from probability_map import stereo_support
    patch = np.array([[x*.01, y*.01, 1.] for x in range(3) for y in range(3)])
    points = np.vstack((patch, [[.01, .01, 1.15],[.7, .2, 1.]]))
    assert stereo_support(points,points[:,2]).tolist()==[True]*9+[False]*2


def test_rejected_stereo_cannot_clear_or_make_permanent_wall():
    m=small()
    m.observe(1,'a',START,EMPTY,END,sonar=False,tentative=np.array([[.85,.05,.05]]))
    assert not m.odds.reshape(m.shape)[8:].any()
    assert not m.blocked.any()
    m.observe(2,'a',START,EMPTY,END,sonar=False)
    assert m.snapshot()[15,0,0]==0
    assert m.snapshot()[21,0,0]==-1


def test_weak_prefix_is_recorded_but_cannot_change_clearance():
    m=small()
    m.observe(1,'a',START,EMPTY,EMPTY,sonar=False,
              tentative=np.array([[.85,.05,.05]]), weak_ends=END.repeat(20,axis=0))
    assert np.array_equal(np.flatnonzero(m.weak_rays.reshape(m.shape)[:,0,0]),np.arange(3,8))
    assert m.weak_hits.sum()==1 and m.weak_rays.max()==1
    assert not m.odds.any() and (m.snapshot()==-1).all()


def test_travel_samples_do_not_bridge_jumps_or_certify_empty_water():
    m=small()
    for tick, pos in [(1,START), (2,END[0])]:
        m.observe(tick,'a',START,EMPTY,EMPTY,sonar=True)
        m.record_center(tick,'a',pos)
    assert (m.snapshot()==-1).all()
    assert m.candidate_free.sum()==2
    assert m.passage.reshape(m.shape)[12,0,0]==0
    with pytest.raises(ValueError):
        m.record_center(1,'a',START)


def test_nearby_weak_crossings_need_separate_views_and_no_conflict():
    m=small()
    target=np.array([.85,.05,.05])
    m.observe(1,'a',START,EMPTY,EMPTY,sonar=True)
    m.record_center(1,'a',target+[.2,0,0])
    for tick in (2,900000002):
        m.observe(tick,'a',START,EMPTY,EMPTY,sonar=False,weak_ends=END)
    m.snapshot()
    k=m.keys(target)
    assert not m.candidate_free[k]
    m.observe(1800000002,'a',START+[.2,0,0],EMPTY,EMPTY,sonar=False,weak_ends=END)
    assert m.snapshot().ravel()[k]==-1 and m.candidate_free[k]
    m.observe(1900000002,'a',START,target[None],EMPTY,sonar=True)
    m.snapshot()
    assert not m.candidate_free[k]


def test_navigation_prefix_changes_cost_without_authorizing_motion():
    from risk_route import fields
    m=small()
    m.observe(1,'a',START,EMPTY,EMPTY,sonar=False,weak_ends=END.repeat(10,axis=0))
    state=m.snapshot(navigation=True)
    near=m.keys(np.array([[.55,.05,.05]]))[0]
    far=m.keys(np.array([[1.95,.05,.05]]))[0]
    assert np.isclose(m.navigation_odds[near],-.225)
    assert np.isclose(m.navigation_odds[far],-.1125)
    assert (state==-1).all() and not m.odds.any()
    # Isolate the planning cost in a box wide enough for the robot.
    shape=(18,18,18)
    args=(np.full(shape,-1),np.zeros(shape,bool),np.zeros(shape),.1)
    kw=dict(weak_rays=np.ones(shape),weak_hits=np.zeros(shape))
    baseline=fields(*args,**kw,navigation_odds=np.zeros(shape))
    lower=fields(*args,**kw,navigation_odds=np.full(shape,m.navigation_odds[near]))
    assert lower[0][9,9,9]<baseline[0][9,9,9]
    assert not lower[1].any()
    m.observe(2,'a',START,EMPTY,EMPTY,sonar=False,tentative=np.array([[.55,.05,.05]]))
    m.snapshot(navigation=True)
    assert m.navigation_odds[near]==0
    m.observe(3,'a',START,np.array([[1.95,.05,.05]]),EMPTY,sonar=True)
    m.snapshot(navigation=True)
    assert m.navigation_odds[far]==0


def test_pending_weak_requires_later_trusted_crossing():
    m=small()
    hit=np.array([[.85,.05,.05]])
    key=m.keys(hit)[0]
    m.observe(1,'a',START,EMPTY,END,sonar=False,tentative=hit)
    assert m.pending_weak[key]
    m.observe(2,'a',START,EMPTY,EMPTY,sonar=False,weak_ends=END)
    assert m.pending_weak[key]
    m.observe(3,'a',START,EMPTY,END,sonar=True)
    assert not m.pending_weak[key] and m.weak_hits[key]==1 and m.odds[key]<0
    m.observe(4,'a',START,EMPTY,END,sonar=False,tentative=hit)
    assert m.pending_weak[key] and m.weak_hits[key]==2


def test_weak_conflict_needs_cross_sensor_evidence_and_isolation():
    m=small()
    point=np.array([[1.15,.05,.05]])
    key=m.keys(point)[0]
    def weak(t,cluster=point):
        m.observe(t,'a',START,EMPTY,EMPTY,sonar=False,tentative=cluster,isolated=np.ones(len(cluster),bool))
    weak(1)
    assert not m.soft_conflicts()[key]
    for t in range(2,10):
        m.observe(t,'a',START,EMPTY,END,sonar=True)
    weak(10)
    assert not m.soft_conflicts()[key]
    m.observe(11,'a',START,EMPTY,END,sonar=False)
    weak(12)
    weak(13)
    assert m.soft_conflicts()[key] and m.pending_weak[key] and m.odds[key]==-8
    weak(14)
    assert not m.soft_conflicts()[key]
    m.observe(15,'a',START,EMPTY,END,sonar=True)
    m.observe(16,'a',START,EMPTY,EMPTY,sonar=False,tentative=point)
    weak(17)
    assert not m.soft_conflicts()[key]
    m.observe(18,'a',START,point,END,sonar=True)
    assert not m.soft_conflicts()[key]


def test_joint_support_does_not_soften_three_point_cluster():
    m=small()
    key=m.keys(np.array([[1.15,.05,.05]]))[0]
    for t in range(1,10):
        m.observe(t,'a',START,EMPTY,END,sonar=t%2==0)
    m.check_isolation=True
    pts=np.array([[1.15,.05,.05],[1.16,.05,.05],[1.17,.05,.05]])
    m.stereo(10,'a',START,pts,[0.,2**-.5,0.,2**-.5],100.)
    assert m.pending_weak[key] and not m.soft_conflicts()[key]


@pytest.mark.parametrize('case', ['spot','line','blank','border','repeat','single_source','sonar','four'])
def test_tiny_bright_patch_requires_independent_free_history(case):
    m=small()
    m.check_isolation=True
    xyz=np.array([[1.15,.05,.05],[1.15,.044,.05],[1.15,.05,.044]])
    if case=='four':
        xyz=np.vstack([xyz,[1.15,.044,.044]])
    key=m.keys(xyz)[0]
    for t in range(1,10):
        m.observe(t,'a',START,EMPTY,END,sonar=case!='single_source' and t%2==0)
    if case=='sonar':
        m.observe(10,'a',START,xyz[:1],EMPTY,sonar=True)
    y,x=np.indices((64,64))
    cx=4 if case=='border' else 32
    gray=np.full((64,64),38,np.uint8)
    if case!='blank':
        gray[(x-cx+2)**2+(y-30)**2<=25]=170
    if case=='line':
        gray[:,28:32]=170
    for t in ([11,12] if case=='repeat' else [11]):
        m.stereo(t,'a',START,xyz,[0.,2**-.5,0.,2**-.5],100.,
                 intrinsics=np.array([1100,1100,cx,32]),gray=gray)
    assert bool(m.soft_conflicts()[key])==(case=='spot')
    if case=='spot':
        assert m.pending_weak[key] and m.weak_streak[key]==2 and m.odds[key]==-8


def test_live_sonar_native_scale_before_cap_and_no_return():
    from scipy.spatial.transform import Rotation
    from b0.mapping.fls_free import MARGIN_M, projected_free_ends
    image = np.zeros((256, 9), np.uint8)
    image[255-30, :3] = 25
    image[255-90, 4:7] = 25
    r = Rotation.identity()
    ends = projected_free_ends(image, START, r, r, np.tile([1.,0.,0.], (9,1)),
                               shape=image.shape, min_range=.2, max_range=30., limit_m=6.)
    np.testing.assert_allclose(ends-START, [[.2+30*29.8/256-MARGIN_M,0,0], [6,0,0]])


def test_same_stamp_sonar_origins_blind_zones_and_blockers():
    m = small()
    side = np.array([.45,.05,.05])
    hit = np.array([[1.85,.05,.05]])
    m.observe(1, 'a', START, hit, EMPTY, sonar=True,
              extra_rays=[(side, END, .5), (side, END, .5)])
    odds = m.odds.reshape(m.shape)[:,0,0]
    assert not odds[:9].any()
    assert np.all(odds[9:18] == -1)
    assert odds[18] == 2 and not odds[19:].any()
    m.observe(1, 'a', START, EMPTY, EMPTY, sonar=False)
    with pytest.raises(ValueError):
        m.observe(1, 'a', START, EMPTY, END, sonar=True)


def test_live_fans_keep_individual_stamps_and_use_native_bins():
    from collections import Counter
    from types import SimpleNamespace
    from scipy.spatial.transform import Rotation
    import sonar_hardware
    from live_probability_map import ProbabilityMapNode
    from b0.mapping.sonar_cloud import fan_directions

    node = ProbabilityMapNode.__new__(ProbabilityMapNode)
    node.epoch, node.pending, node.latest_stamp = 'live', {}, 0
    node.counts, node.cloud_buf = Counter(), []
    node._pose_at = lambda stamp: (np.zeros(3), Rotation.identity())
    node.lo, node.hi = np.full(3, -12.), np.full(3, 12.)
    node.fans, node.sonar_stats, node.sonar_stamps = {}, {}, {}
    samples = []
    node.volume = SimpleNamespace(observe=lambda *a, **kw: samples.append((a, kw)),
                                  record_center=lambda *a: None)
    layout = sonar_hardware.layout_for('echo_omniscan3d')
    for spec in layout.sensors:
        node.fans[spec.name] = (spec, fan_directions(spec.beams, spec.horizontal_fov),
                                *sonar_hardware.mount(spec))
        node.sonar_stats[spec.name] = Counter()
        image = np.zeros((spec.bins, spec.beams), np.uint8)
        image[255-90, 5:8] = 25
        header = SimpleNamespace(stamp=SimpleNamespace(sec=1, nanosec=0), frame_id=spec.frame)
        msg = SimpleNamespace(header=header, data=image.tobytes(), encoding='mono8',
                              width=spec.beams, height=spec.bins, step=spec.beams)
        node.on_fls(spec.name, msg)
    assert len(node.pending) == 1
    stamp = 10**9
    node._apply_fls(stamp, node.pending.pop((stamp, 0)))
    args, kw = samples.pop()
    assert len(args[3]) == 9
    assert [r[2] for r in kw['extra_rays']] == [.5, .5]
    for center, ends, _ in [(args[2],args[4],kw['blind']), *kw['extra_rays']]:
        np.testing.assert_allclose(np.linalg.norm(ends-center, axis=1), [6.])
    msg.header.stamp.nanosec = 1
    node.on_fls(spec.name, msg)
    node._apply_fls(stamp+1, node.pending.pop((stamp+1, 0)))
    assert node.sonar_stamps[layout.fls.name] == stamp
    assert node.sonar_stamps[spec.name] == stamp+1
