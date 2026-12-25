from pathlib import Path
import sys

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "stage3"))
from rear_pillar_survey_reference import (
    FRONT_STATION_S, REAR_STATION_S, RECOVERY_END_S, TASK_SECONDS, reference,
    source_with_rear_survey_window, within_corridor,
)


def test_route_has_physical_clearance_and_faces_the_same_structure():
    anchor = np.array([-5.15, 0., 2.5, 0.])
    center = np.array([-1.3, 0.])
    route = np.stack([reference(anchor, t) for t in np.linspace(0., TASK_SECONDS, 1001)])
    assert all(within_corridor(anchor, p) for p in route)
    assert np.linalg.norm(route[:, :2] - center, axis=1).min() > .75 + .55
    assert np.linalg.norm(route[:, :2] - [1., 2.5], axis=1).min() > .55 + .55
    front = reference(anchor, FRONT_STATION_S)
    east = reference(anchor, (FRONT_STATION_S + REAR_STATION_S) / 2)
    rear = reference(anchor, REAR_STATION_S)
    assert front[0] < center[0] < rear[0] and east[1] > center[1] + 1.
    for pose in (front, east, rear):
        optical_heading = np.array([np.cos(pose[3]), np.sin(pose[3])])
        direction = center - pose[:2]
        assert np.allclose(optical_heading, direction / np.linalg.norm(direction))
    assert not within_corridor(anchor, np.array([-1.3, .5, 2.5, 0.]))


def test_isolated_recovery_window_does_not_relax_immediate_pause_or_recovery_conditions():
    root = Path(__file__).resolve().parents[2]
    source = (root/'evidence/phase2/stage2-acceptance-20261208/pilot.py').read_text()
    updated = source_with_rear_survey_window(source)
    assert RECOVERY_END_S > TASK_SECONDS
    assert updated.replace(f'self.tick-self.started>{RECOVERY_END_S}*NS', 'self.tick-self.started>45*NS') == source
    assert 'self.tick-self.pause_source_ns>2*NS' in updated


def test_angled_comparison_preserves_horizontal_route_and_changes_only_camera_pose():
    anchor = np.array([-5.15, 0., 2.5, 0.])
    ts = np.linspace(0., TASK_SECONDS, 1001)
    base = np.stack([reference(anchor,t) for t in ts])
    alternative = np.stack([reference(anchor,t,angled=True) for t in ts])
    assert np.array_equal(base[:,:2], alternative[:,:2])
    assert all(within_corridor(anchor,p,angled=True) for p in alternative)
    assert np.isclose(np.ptp(alternative[:,2]), .70)
    assert np.max(np.abs(alternative[:,3]-base[:,3])) > .29


def test_side_scan_preserves_optical_pass_and_points_starboard_at_rear_wall():
    from rear_pillar_survey_reference import SIDE_TASK_SECONDS, SIDE_TURN_END_S, side_scan_reference

    anchor = np.array([-5.15, 0., 2.5, 0.])
    center = np.array([-1.3, 0.])
    for t in np.linspace(0., TASK_SECONDS, 101):
        assert np.array_equal(reference(anchor, t), side_scan_reference(anchor, t))
    for t in np.linspace(TASK_SECONDS, SIDE_TASK_SECONDS, 300):
        pose = side_scan_reference(anchor, t)
        assert within_corridor(anchor, pose)
        assert np.linalg.norm(pose[:2]-[1.,2.5]) > 1.10
        assert np.linalg.norm(pose[:2]-center) > 1.30
        if t >= SIDE_TURN_END_S:
            right = [-np.sin(pose[3]), np.cos(pose[3])]
            target = center-pose[:2]
            assert np.allclose(right, target/np.linalg.norm(target))
    assert np.linalg.norm(side_scan_reference(anchor, TASK_SECONDS+1e-6) -
                          side_scan_reference(anchor, TASK_SECONDS)) < 1e-9


def test_equal_azimuth_laps_keep_standoff_from_both_piers_and_crate():
    from rear_pillar_survey_reference import (ring_corridor,ring_reference,RING_SECONDS,
                                              RING_START,LOWER_START,LAP_S)
    origin=np.array([-5.15,0.,2.5,0.])
    for t in np.linspace(0,RING_SECONDS,2001):
        assert ring_corridor(origin,ring_reference(origin,t))
    for s in np.linspace(0,LAP_S,361):
        a,b=(ring_reference(origin,t+s) for t in (RING_START,LOWER_START))
        assert np.allclose(b[:3]-a[:3],[0.,0.,.36])
        assert np.isclose(b[3]-a[3],-2*np.pi)
        assert np.allclose(a[:2]+1.76*np.array([np.cos(a[3]),np.sin(a[3])]),[-1.3,0.])
    assert not ring_corridor(origin,[-2.5,-1.8,2.5])


def test_temporal_gate_requires_b0_rings(monkeypatch, capsys):
    import pytest
    import run_b0_multiview_survey as survey

    monkeypatch.setattr(sys, 'argv', ['survey', '--pillar-strict-temporal'])
    with pytest.raises(SystemExit) as error:
        survey.main()
    assert error.value.code == 2
    assert 'requires B0 pillar rings' in capsys.readouterr().err


def test_pillar_sonar_width_changes_only_explicit_fusion_setting():
    import pytest
    from run_b0_multiview_survey import pillar_estimator_command

    base = ['node', '-p', 'sonar_beam_min_run:=3', '-p', 'sonar_beam_threshold_u8:=18']
    assert pillar_estimator_command(base, 'fusion', 2) == [*base[:2], 'sonar_beam_min_run:=2', *base[3:]]
    assert pillar_estimator_command(base, 'fusion') == base
    assert base[2] == 'sonar_beam_min_run:=3'
    for bad in ([], base+base, ['sonar_beam_min_run:=4'], base+['sonar_beam_min_run:=2']):
        with pytest.raises(ValueError):
            pillar_estimator_command(bad, 'fusion', 2)
    with pytest.raises(ValueError):
        pillar_estimator_command(base, 'vio', 2)


def test_full_budget_only_changes_iteration_limit(tmp_path):
    import pytest
    import run_b0_multiview_survey as survey

    config = tmp_path / 'app.yaml'
    before = 'numKeyframes: 5\n  maxNoKeypoints: 400\n  maxIterations: 10\n'
    config.write_text(before)
    survey.apply_pillar_full_budget(config)
    assert config.read_text() == before.replace('10', '20')
    with pytest.raises(ValueError):
        survey.apply_pillar_full_budget(config)


def test_full_budget_profiles_require_rings(monkeypatch, capsys):
    import pytest
    import run_b0_multiview_survey as survey

    for flag in ('--pillar-full-budget', '--pillar-480p-entry', '--pillar-historical-pnp=on'):
        monkeypatch.setattr(sys, 'argv', ['survey', flag])
        with pytest.raises(SystemExit) as error:
            survey.main()
        assert error.value.code == 2
        assert flag.split('=')[0] in capsys.readouterr().err
