from pathlib import Path
import sys
import numpy as np
import pytest

sys.path.insert(0,str(Path(__file__).resolve().parents[2] / "stage3"))
from native_fls.live_detour import ODOM, direction


@pytest.fixture
def grid():
    state=np.zeros((32,32,32),'i1')
    return dict(state=state,origin=np.zeros(3),resolution=.1,measured=state==0,
                log_odds=np.zeros_like(state),weak_hits=np.zeros_like(state),weak_rays=np.zeros_like(state),
                pending_weak=state!=0,hit_count=np.zeros_like(state),raw_sonar=state!=0,
                independent_view=state!=0,near_votes=np.zeros_like(state),
                epoch='a',frame=ODOM,stamp=1000,front=np.array([1.,0.,0.]),body=np.full(3,1.5),
                right_path=True,blocked=[False,True])


def check(grid,age=0):
    return direction(grid,1000+age,'a',np.full(3,1.5),0.,np.zeros(2))


def test_right_is_negative_map_y_and_respects_unknown_and_obstacles(grid):
    assert check(grid)=='right'
    grid['state'][15,11,15]=-1
    assert check(grid)=='unknown_new'
    grid['state'][15,11,15]=1
    assert check(grid)=='occupied'
    grid['state'][15,11,15]=0
    grid['state'][15,21,15]=1
    assert check(grid)=='right'


@pytest.mark.parametrize('key,value,reason',[
    ('epoch','b','frame'),('frame','sweep_shadow','frame'),
    ('blocked',[True,True],'no_preview'),('blocked',[False,False],'no_preview'),
    ('front',[0.,1.,0.],'map_pose'),('body',np.full(3,1.55),'map_pose'),
    ('right_path',False,'no_side_path')])
def test_detour_requires_current_matching_map_and_path(grid,key,value,reason):
    assert check(grid,-1)=='map_age' and check(grid,500_000_001)=='map_age'
    grid[key]=value
    assert check(grid)==reason


def test_retreat_only_from_unconfirmed_optical_margin(grid):
    idx=(15,19,15)
    grid['state'][idx]=-1
    grid['log_odds'][idx]=3
    grid['hit_count'][idx]=4
    grid['independent_view'][idx]=True
    assert check(grid)=='right'
    assert direction(grid,1000,'a',grid['body'],0.,np.array([0.,.003]))=='occupied'
    grid['raw_sonar'][idx]=True
    assert check(grid)=='occupied'
    grid['raw_sonar'][idx]=False
    grid['state'][idx]=1
    assert check(grid)=='occupied'
    grid['state'][idx]=0
    grid['log_odds'][idx]=0
    grid['hit_count'][15,18,15]=1
    assert check(grid)=='endpoint'


def test_short_step_respects_actual_drift_and_new_unknown(grid):
    grid['state'][15,10,15]=-1
    assert check(grid)=='right'
    assert direction(grid,1000,'a',grid['body'],0.,np.array([.03,0.]))=='invalid_motion'
    grid['state'][15,11,15]=-1
    assert check(grid)=='unknown_new'


def test_isolated_minimal_patch_remains_tentative():
    from probability_map import ProbabilityMap, stereo_support
    points=np.array([[i*.005,j*.005,1.] for i in range(3) for j in range(3)])
    assert stereo_support(points,points[:,2]).all()
    assert not stereo_support(points,points[:,2],check_isolation=True).any()
    volume=ProbabilityMap(origin=(-2,-2,-2),shape=(40,40,40),check_isolation=True)
    volume.stereo(1,'e',np.zeros(3),points,[0,0,0,1],100.)
    key=volume.keys(points)[0]
    assert volume.pending_weak[key] and not volume.hit_count[key]
    assert not volume.sources[key] and not volume.odds[key]
    compact=np.vstack((points,[.015,.01,1.]))
    assert not stereo_support(compact,compact[:,2],check_isolation=True).any()
    supported=np.vstack((points,[.04,.01,1.]))
    assert stereo_support(supported,supported[:,2],check_isolation=True)[:9].all()


def test_continuous_narrow_surface_and_sonar_survive_isolation():
    from probability_map import ProbabilityMap, stereo_support
    line=np.array([[i*.004,0.,1.] for i in range(23)])
    assert stereo_support(line,line[:,2],check_isolation=True).all()
    volume=ProbabilityMap(origin=(-2.,-2.,-2.),shape=(40,40,40),check_isolation=True)
    small=np.array([[i*.005,j*.005,1.] for i in range(4) for j in range(4)])
    assert not stereo_support(small,small[:,2],check_isolation=True).any()
    volume.observe(1,'e',np.zeros(3),small[:1],np.empty((0,3)),sonar=True)
    volume.stereo(2,'e',np.zeros(3),small,[0,0,0,1],100.)
    key=volume.keys(small)[0]
    assert volume.sonar[key] and volume.hit_count[key]==2
    assert volume.snapshot().ravel()[key]==1


def test_damped_short_step_keeps_active_strip_and_strong_veto(grid):
    def side(v):
        return direction(grid,1000,'a',grid['body'],0.,np.asarray(v),damped=True)
    grid['state'][15,19,15]=-1
    grid['log_odds'][15,19,15]=3
    grid['hit_count'][15,19,15]=3
    assert side([0,.003])=='right'
    grid['raw_sonar'][15,19,15]=True
    assert side([0,.003])=='occupied'
    grid['raw_sonar'][15,19,15]=False
    grid['state'][15,19,15]=1
    assert side([0,.003])=='occupied'
    grid['state'][15,19,15]=-1
    grid['state'][15,11,15]=-1
    assert side([0,.003])=='unknown_new'
    grid['state'][15,11,15]=0
    grid['state'][18,15,15]=-1
    assert side([.003,0])=='right'
    assert side([.015,0])=='unknown_new'
    grid['hit_count'][18,15,15]=1
    assert side([.003,0])=='endpoint'


def test_dwell_ends_on_pause_and_does_not_bridge_log_gaps():
    from native_fls.score_detour import right_intervals
    def step(ms,decision='right'):
        return dict(event='detour',source_ns=ms*10**6,decision=decision)
    rows=[step(0),step(250),dict(event='tracking_loss',source_ns=300000000),
          step(800),step(1300),step(1400,'occupied')]
    assert right_intervals(rows,0,1500000000)==[
        (0,300000000),(800000000,800000000),(1300000000,1400000000)]


def test_station_requires_fresh_matching_measurements_and_resets():
    from native_fls.station import StationBrake
    b=StationBrake()
    now=2_000_000_000
    g=dict(stamp=now,epoch='a',station=np.array([-1.,0.,now,.02,0.]))
    def step():
        tau=np.ones(6)
        mode=b.apply(now,'a',g,np.zeros(6),np.zeros(6),tau)
        assert np.all(tau[2:]==1)
        return mode,tau[:2]
    assert step()[0]=='xy'
    g['station'][0]+=.01
    g['station'][3]-=.01
    np.testing.assert_allclose(step()[1],[-.18,.18])
    g['station'][2]=0
    assert step()[0]=='x'
    b.reset()
    assert step()[1][0]==0
    g['stamp']=now-500000001
    assert step()[0]=='fallback'
    g.update(stamp=now,epoch='b')
    assert step()[0]=='fallback'


def test_prescan_stops_translation_then_rejoins_reference():
    from sonar_sweep_reference import prescan_reference,approach_reference,PRESCAN_S
    anchor=np.array([.2,.4,2.5,.2])
    poses=np.array([prescan_reference(anchor,t) for t in np.linspace(11,11+PRESCAN_S,201)])
    assert np.allclose(poses[:,:3],poses[0,:3])
    assert np.isclose(poses[:,3].max()-anchor[3],np.deg2rad(24))
    assert np.max(np.abs(np.diff(poses[:,3])))<.009
    np.testing.assert_allclose(prescan_reference(anchor,47+PRESCAN_S),approach_reference(anchor,47))


def test_weighting_only_uses_existing_free_state(grid):
    cell=(15,11,15)
    grid['soft_conflict']=np.zeros_like(grid['pending_weak'])
    grid['weak_hits'][cell]=1
    grid['pending_weak'][cell]=True
    grid['log_odds'][cell]=-3
    def probe_side():
        return direction(grid,1000,'a',grid['body'],0.,np.zeros(2),damped=True,weight_isolated=True)
    assert probe_side()=='unknown_new'
    grid['soft_conflict'][cell]=True
    assert probe_side()=='right' and check(grid)=='unknown_new'
    grid['state'][cell]=-1
    assert probe_side()=='unknown_new'
    grid['state'][cell]=1
    assert probe_side()=='occupied'
    grid['state'][cell]=0
    grid['hit_count'][cell]=1
    assert probe_side()=='endpoint'


def test_disconnected_stereo_islands_do_not_confirm_each_other():
    from probability_map import ProbabilityMap, stereo_support
    patch = np.array([[i*.006,j*.006,.85] for i in range(3) for j in range(3)])
    points = np.vstack((patch, patch + [.075,0.,0.]))
    assert stereo_support(points, points[:,2]).all()
    assert not stereo_support(points, points[:,2], check_isolation=True).any()
    volume = ProbabilityMap(origin=(-2.,-2.,-2.), shape=(40,40,40), check_isolation=True)
    volume.stereo(1,'e',np.zeros(3),points,[0,0,0,1],100.)
    keys = volume.keys(points)
    assert volume.pending_weak[keys].all()
    assert not volume.hit_count[keys].any()
    assert not volume.soft_conflicts()[keys].any()


def test_two_subthreshold_pixel_islands_do_not_pool_their_nine_points():
    from probability_map import ProbabilityMap
    k=np.array([834.,834.,640.,360.])
    uv=np.array([(u,v) for u in (948,954) for v in (354,360)] +
                [(u,v) for u in (978,984) for v in (342,348)] + [(990,342)])
    z=np.array([.80]*4+[.787]*5)
    xyz=np.c_[(uv-k[2:])*z[:,None]/k[:2],z]
    volume=ProbabilityMap(origin=(-2.,-2.,-2.),shape=(40,40,40),check_isolation=True)
    volume.stereo(1,'e',np.zeros(3),xyz,[0,0,0,1],100.,intrinsics=k)
    assert not volume.hit_count.any()
    assert volume.pending_weak[volume.keys(xyz)].all()


def test_connected_thin_line_and_sonar_evidence_survive_pixel_check():
    from probability_map import ProbabilityMap
    k=np.array([834.,834.,640.,360.])
    uv=np.array([(u,360) for u in range(600,697,6)])
    xyz=np.c_[(uv-k[2:])*.8/k[:2],np.full(len(uv),.8)]
    volume=ProbabilityMap(origin=(-2.,-2.,-2.),shape=(40,40,40),check_isolation=True)
    volume.stereo(1,'e',np.zeros(3),xyz,[0,0,0,1],100.,intrinsics=k)
    assert volume.hit_count[volume.keys(xyz)].all()
    other=xyz[:4]+[0.,.4,0.]
    volume.observe(2,'e',np.zeros(3),other[:1],np.empty((0,3)),sonar=True)
    volume.stereo(3,'e',np.zeros(3),np.vstack((other,xyz)),[0,0,0,1],100.,intrinsics=k)
    key=volume.keys(other)[0]
    assert volume.sonar[key] and volume.hit_count[key]==2


def test_pose_only_ping_cannot_authorize_right_step(grid):
    grid['pose_only']=True
    assert check(grid)=='no_return'


def test_restart_checks_margin_and_distinct_maps(grid):
    from native_fls.live_detour import RestartGate
    gate=RestartGate()
    grid['soft_conflict']=np.zeros_like(grid['state'],dtype=bool)
    def step(stamp, status='right', epoch='a'):
        grid['stamp']=stamp
        grid['epoch']=epoch
        return gate.update(status,grid,grid['body'],0.,np.zeros(2),True)

    assert step(1)=='right'
    assert step(2,'unknown_new')=='unknown_new'
    grid['state'][11,11,15]=-1
    assert check(grid)=='right'
    assert step(3)=='restart_margin'
    assert step(4)=='restart_margin'
    grid['state'][11,11,15]=0
    assert step(5)=='restart_wait'
    assert step(5)=='restart_wait'
    assert step(6,'corner')=='corner'
    assert step(7)=='restart_wait'
    assert step(8,epoch='b')=='restart_wait'
    assert step(9,epoch='b')=='right'
    assert step(10,'occupied')=='occupied'


@pytest.mark.parametrize('yaw',[0.,np.pi/2])
def test_b0_camera_does_not_extend_to_outer_corner(grid,yaw):
    from native_fls.live_detour import probe, SIDE_SPEED, world_xy
    pos=grid['body']
    grid['soft_conflict']=np.zeros_like(grid['state'],dtype=bool)
    def index(x,y):
        return (*np.floor((pos[:2]+world_xy(yaw,[x,y]))/.1).astype(int),15)
    def side(split=True,restart=False):
        return probe(grid,pos,world_xy(yaw,[0.,-1.]),np.zeros(2),yaw,limit=SIDE_SPEED,
                     retreat=True,damped=True,reconcile=True,weight_isolated=True,
                     b0_footprint=split,restart=restart)['reason']
    corner=index(.35,-.35)
    grid['state'][corner]=-1
    grid['weak_hits'][corner]=30
    grid['pending_weak'][corner]=True
    assert side(False)=='unknown_new'
    assert side()=='clear'
    assert grid['pending_weak'][corner]
    assert side(restart=True)=='unknown_new'
    grid['state'][index(.25,-.35)]=-1
    assert side()=='unknown_new'
    grid['state'][index(.25,-.35)]=0
    grid['hit_count'][corner]=1
    assert side()=='endpoint'
    grid['state'][corner]=1
    assert side()=='occupied'


def test_split_footprint_keeps_camera_strip_and_drift_limit(grid):
    from native_fls.live_detour import probe, SIDE_SPEED
    def side(drift):
        return probe(grid,grid['body'],np.array([0.,-1.]),np.array([drift,0.]),0.,
                     limit=SIDE_SPEED,retreat=True,damped=True,b0_footprint=True)['reason']
    # One grid column spans the camera and the artificial corner of the
    # bounding box. The narrower camera sweep still enters this column.
    grid['origin'][1]=-.06
    grid['state'][18,12,15]=-1
    assert side(0.)=='unknown_new'
    grid['origin'][1]=0.
    grid['state'][18,12,15]=0
    grid['state'][18,11,15]=-1
    assert side(0.)=='clear'
    assert side(.018)=='unknown_new'


@pytest.mark.parametrize('stop', ['distance', 'timeout', 'epoch', 'corner', 'occupied', 'unknown'])
def test_forward_offset_one_shot_rechecks_each_command(grid, stop):
    from native_fls.live_detour import ForwardOffset
    grid['soft_conflict'] = np.zeros_like(grid['pending_weak'])
    gate = ForwardOffset()

    def step(status='unknown_new', x=0.):
        return gate.update(status, grid, grid['body'], 0., np.zeros(2), x)

    assert step() == step() == 'unknown_new'
    grid['stamp'] += 200_000_000
    assert step() == 'offset_forward'
    if stop == 'epoch':
        grid['epoch'] = 'b'
    elif stop == 'timeout':
        grid['stamp'] += 5_000_000_001
    elif stop in ('occupied', 'unknown'):
        grid['state'][18,15,15] = 1 if stop == 'occupied' else -1
        grid['measured'][18,15,15] = False
    status = 'corner' if stop == 'corner' else 'unknown_new'
    assert step(status, .051 if stop == 'distance' else 0.) == status
    assert gate.done
    assert step() == 'unknown_new'


def test_forward_offset_requires_clear_projected_side(grid):
    from native_fls.live_detour import ForwardOffset
    grid['soft_conflict'] = np.zeros_like(grid['pending_weak'])
    grid['state'][15,11,15] = -1
    gate = ForwardOffset()
    for i in range(3):
        grid['stamp'] += 200_000_000
        assert gate.update('unknown_new', grid, grid['body'], 0., np.zeros(2), 0.) == 'unknown_new'
    assert gate.start is None


def test_offset_waits_for_two_stationary_maps_and_yields_to_restart_gate(grid):
    from native_fls.live_detour import ForwardOffset
    grid['soft_conflict'] = np.zeros_like(grid['pending_weak'])
    gate = ForwardOffset()

    def step(drift=0., status='unknown_new'):
        grid['stamp'] += 200_000_000
        return gate.update(status, grid, grid['body'], 0., np.array([0., drift]), 0.)

    assert step() == 'unknown_new'
    assert step(.002) == 'unknown_new'
    assert step() == 'unknown_new'
    grid['epoch'] = 'b'
    assert step() == 'unknown_new'
    assert step() == 'offset_forward'
    assert step(status='restart_wait') == 'restart_wait'
    assert gate.done
    assert step(status='right') == 'right'


def test_pause_context_counts_once_without_future_samples():
    from native_fls.score_detour import pause_context

    def row(ms, reason, stream='odometry'):
        return dict(event='snapshot', output_ns=ms*1_000_000, reason=reason, stream=stream)

    snapshots = [row(99, 'late'), row(70, 'old'), row(100, 'depth', 'pressure'),
                 row(101, 'future'), row(150, 'selected_source_admitted')]
    assert pause_context([t*1_000_000 for t in (60, 100, 151, 152)], snapshots) == {
        'unmatched': 2, 'late': 1, 'future': 1}
