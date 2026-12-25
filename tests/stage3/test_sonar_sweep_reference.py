from pathlib import Path
import sys
import numpy as np

sys.path.insert(0,str(Path(__file__).resolve().parents[2] / "stage3"))
from sonar_sweep_reference import SECONDS, CURVE, reference, corridor
from site_survey_reference import corridor as original_corridor


def test_trajectory_bounds_and_clearance():
    times=np.arange(0,SECONDS,.1)
    speed=CURVE(times,1)
    assert np.linalg.norm(speed[:,:3],axis=1).max()<.20
    assert abs(speed[:,3]).max()<.12
    anchor=np.array([.1,-.1,2.5,.24])
    assert all(corridor(anchor,reference(anchor,t)) for t in times)
    assert not original_corridor(anchor,reference(anchor,105))
    for x,y in [(3.85,0),(6.15,2.5),(2.15,-2.6)]:
        assert not corridor(np.zeros(4),np.array([x,y,-1.53,0]))


def test_fan_points_through_all_face_widths():
    for t0 in (35,61):
        x,y,z,yaw=CURVE(np.linspace(t0,t0+15,151)).T
        x_hit=x+(-2.05-y)*np.cos(yaw)/np.sin(yaw)
        assert min(x_hit)<1.60 and max(x_hit)>2.70
    for center,starts in [((3.85,0),(105,199,293)),((6.15,2.5),(414,508,602))]:
        for t in starts:
            x,y,z,yaw=CURVE(np.linspace(t,t+78,781)).T
            delta=np.array(center)-np.column_stack((x,y))
            # Within one 5 cm evaluation tolerance even through the transfer turn.
            assert np.all(delta[:,0]*np.cos(yaw)+delta[:,1]*np.sin(yaw)>0)
            assert np.max(abs(delta[:,0]*np.sin(yaw)-delta[:,1]*np.cos(yaw)))<.05
            assert np.isclose(abs(yaw[-1]-yaw[0]),2*np.pi)


def test_return_to_cruise_depth_before_unpowered_tail():
    assert np.isclose(CURVE(685)[2],-1.53)
    np.testing.assert_allclose(CURVE(SECONDS)[[0,1,3]],CURVE(685)[[0,1,3]])
    np.testing.assert_allclose(CURVE(SECONDS)[2],0.)
    np.testing.assert_allclose(CURVE(SECONDS-5),CURVE(SECONDS))


def test_quick_sweep_targets_both_piers_with_two_complete_bands():
    from sonar_sweep_reference import QUICK_CURVE, QUICK_PERIOD, QUICK_LAPS, QUICK_END
    t = np.arange(0, QUICK_END, .05)
    speed = QUICK_CURVE(t, 1)
    assert np.linalg.norm(speed[:, :3], axis=1).max() < .21
    assert np.abs(speed[:, 3]).max() < .12
    assert all(corridor(np.zeros(4), pose) for pose in QUICK_CURVE(t))
    for name, (cx, cy) in [('main', (3.85, 0)), ('side', (6.15, 2.5))]:
        for level, start in QUICK_LAPS[name].items():
            x, y, z, yaw = QUICK_CURVE(np.linspace(start, start+QUICK_PERIOD, 601)).T
            assert np.allclose(z, -1.52 if level=='high' else .87)
            assert np.all((cx-x)*np.cos(yaw)+(cy-y)*np.sin(yaw)>0)
            assert np.max(abs((cx-x)*np.sin(yaw)-(cy-y)*np.cos(yaw))) < .08
            assert np.isclose(yaw[0]-yaw[-1], 2*np.pi)
    assert QUICK_CURVE(QUICK_END)[2] == 0


def test_area_sweep_two_depths_and_perimeter():
    from sonar_sweep_reference import AREA_CURVE, AREA_WINDOWS, GUARDED_END, area_reference
    end = GUARDED_END['area']
    t = np.arange(0, end, .05)
    poses = AREA_CURVE(t)
    v = AREA_CURVE(t, 1)
    assert np.linalg.norm(v[:, :3], axis=1).max() < .22
    assert abs(v[:, 3]).max() < .12
    assert all(corridor(np.zeros(4), p) for p in poses)
    for (start, stop, _), center in zip(AREA_WINDOWS, [(3.85, 0), (6.15, 2.5)]):
        for a in [start, stop - 60]:
            x, y, z, yaw = AREA_CURVE(np.linspace(a, a+60, 601)).T
            dx, dy = center[0]-x, center[1]-y
            assert np.isclose(abs(yaw[-1]-yaw[0]), 2*np.pi)
            assert np.all(dx*np.cos(yaw)+dy*np.sin(yaw) > 0)
            assert np.max(abs(dx*np.sin(yaw)-dy*np.cos(yaw))) < .08
            assert np.ptp(z) < 1e-8
    assert poses[:, 1].min() < -4.5
    assert np.ptp(poses[poses[:, 1] > 5.7, 0]) > 9.5
    anchor = np.array([-5.15, 0, 2.5, 0.])
    np.testing.assert_allclose(area_reference(anchor, end+10), anchor+AREA_CURVE(end))


def test_crate_upper_traverses_cover_every_side_without_top_pass():
    from sonar_sweep_reference import CRATE_CURVE, GUARDED_END
    from pillar_range_track import SweepObserver
    times = np.arange(0, GUARDED_END['crate'], .05)
    speed = CRATE_CURVE(times, 1)
    assert np.linalg.norm(speed[:, :3], axis=1).max() < .22
    assert np.abs(speed[:, 3]).max() < .12
    assert all(corridor(np.zeros(4), pose) for pose in CRATE_CURVE(times))
    assert SweepObserver(windows=[]).windows == []
    # Horizontal fan intercept only, for route checking, never a map input.
    for start, stop, axis, face in [(37,49,1,-2.05), (73,91,0,1.6),
                                    (107,125,1,-3.15), (141,159,0,2.7)]:
        poses = CRATE_CURVE(np.arange(start,stop,.25))
        dir_xy = np.column_stack((np.cos(poses[:,3]),np.sin(poses[:,3])))
        distance = (face-poses[:,axis])/dir_xy[:,axis]
        assert np.all(distance > 1.4)
        cross = (poses[:,:2]+distance[:,None]*dir_xy)[:,1-axis]-[2.15,-2.6][1-axis]
        counts, _ = np.histogram(cross, bins=np.linspace(-.55,.55,7))
        assert counts.min() >= 3
        assert np.allclose(poses[:,2]+2.5,1.9)


def test_perimeter_keeps_high_traverses_and_raises_pipe_approach():
    from sonar_sweep_reference import (PERIMETER_CURVE, CRATE_UPPER, PERIMETER_WINDOWS,
                                      GUARDED_END, perimeter_reference)
    end = GUARDED_END['perimeter']
    t = np.arange(0, end, .05)
    p, v = PERIMETER_CURVE(t), PERIMETER_CURVE(t, 1)
    assert np.linalg.norm(v[:, :3], axis=1).max() < .22
    assert np.abs(v[:, 3]).max() < .12
    assert all(corridor(np.zeros(4), pose) for pose in p)
    assert p[:, 2].max() <= 1.351
    assert np.ptp(p[p[:,1] > 5.7,0]) > 9.5
    for start, stop, _ in PERIMETER_WINDOWS:
        assert np.isclose(abs(PERIMETER_CURVE(stop)[3]-PERIMETER_CURVE(start)[3]),2*np.pi)
    for tick,x,y,z,angle in CRATE_UPPER[2:]:
        np.testing.assert_allclose(PERIMETER_CURVE(tick+74),[x,y,z,angle-2*np.pi])
    np.testing.assert_allclose(perimeter_reference(np.zeros(4),end+1),p[-1])


def test_pipe_return_is_a_short_independent_route_from_spawn():
    from sonar_sweep_reference import PIPE_CURVE, GUARDED_END, pipe_return_reference
    end = GUARDED_END['pipe-return']
    t = np.arange(0, end, .05)
    poses = PIPE_CURVE(t)
    v = PIPE_CURVE(t, 1)
    np.testing.assert_allclose(pipe_return_reference(np.zeros(4), 0), np.zeros(4))
    np.testing.assert_allclose(pipe_return_reference(np.zeros(4), end+5), poses[-1])
    assert end < 150
    assert np.linalg.norm(v[:, :3], axis=1).max() < .22
    assert abs(v[:, 3]).max() < .12
    assert all(corridor(np.zeros(4), p) for p in poses)
    assert np.ptp(poses[poses[:,1] > 5.7,0]) > 9.5


def test_approach_stays_level_and_holds_before_finish():
    from sonar_sweep_reference import approach_reference, GUARDED_END
    anchor=np.array([.12,-.21,2.5,np.pi/2])
    times=np.linspace(0,GUARDED_END['approach'],621)
    poses=np.array([approach_reference(anchor,t) for t in times])
    assert all(corridor(anchor,p) for p in poses)
    assert np.allclose(poses[:,[0,2,3]],anchor[[0,2,3]])
    assert np.allclose(poses[-51:,1],anchor[1]+2.12)
    assert np.isclose(np.diff(poses[:,1]).max(),.004)
    assert np.all(np.diff(poses[:,1])>=0)
