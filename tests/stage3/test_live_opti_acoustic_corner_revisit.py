import json
from pathlib import Path
import sys
from types import SimpleNamespace

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "stage3"))
import live_opti_acoustic_corner_revisit as corner
import run_b0_live_opti_acoustic as runner
from live_opti_acoustic_box_loop import BOX_CENTER, BOX_HALF_WIDTH, RADIUS_M
from live_opti_acoustic_survey_reference import survey_pilot_source


def test_all_levels_retrace_same_corner_with_the_same_viewing_direction():
    anchor = np.array([4., -2., 2.5, .41])
    c, s = np.cos(anchor[3]), np.sin(anchor[3])
    center = anchor[:2] + np.array([[c,-s],[s,c]]) @ BOX_CENTER
    for level, down in corner.LEVELS:
        start, turn = corner.PASSES[f'{level}_forward']
        _, end = corner.PASSES[f'{level}_reverse']
        forward = np.array([corner.reference(anchor,t) for t in np.linspace(start,turn,201)])
        reverse = np.array([corner.reference(anchor,t) for t in np.linspace(turn,end,201)])
        assert np.allclose(forward,reverse[::-1])
        offset = forward[:,:2]-center
        phi = np.unwrap(np.arctan2(offset[:,1],offset[:,0]))-anchor[3]
        assert phi[0] < 3*np.pi/4 < phi[-1]
        assert np.isclose(phi[-1]-phi[0], np.deg2rad(78.))
        assert np.all(np.diff(phi) >= 0.)
        assert np.allclose(forward[:,2],anchor[2]+down)
        assert np.allclose(np.linalg.norm(offset,axis=1),RADIUS_M)
        assert np.allclose(np.c_[np.cos(forward[:,3]),np.sin(forward[:,3])],-offset/RADIUS_M)
        assert np.linalg.norm(np.diff(forward[:,:2],axis=0),axis=1).max()/.1 < .17


def test_entry_depth_transitions_hold_and_safety_envelope():
    anchor = np.array([-5.15, 0., 2.5, 0.])
    assert all(np.array_equal(corner.entry_reference(anchor,t),corner.reference(anchor,t))
               for t in np.linspace(0.,corner.ENTRY_END_S,101))
    for old,new in (('upper','middle'),('middle','lower')):
        _, start = corner.PASSES[f'{old}_reverse']
        end, _ = corner.PASSES[f'{new}_forward']
        transition = np.array([corner.reference(anchor,t) for t in np.linspace(start,end,121)])
        assert np.allclose(transition[:,[0,1,3]],transition[0,[0,1,3]])
        assert np.all(np.diff(transition[:,2]) >= 0.)
    route = np.array([corner.reference(anchor,t) for t in np.linspace(0.,corner.TASK_SECONDS,1881)])
    assert all(corner.within_corridor(anchor,p) for p in route)
    clearance = np.linalg.norm(np.maximum(0.,np.abs(route[:,:2]-anchor[:2]-BOX_CENTER)-BOX_HALF_WIDTH),axis=1)
    assert clearance.min() > .85
    assert np.array_equal(corner.reference(anchor,183.),route[-1])
    assert corner.TASK_SECONDS == 188. and corner.RECOVERY_DEADLINE_S-corner.TASK_SECONDS >= 55.
    original = (runner.ROOT/'evidence/phase2/stage2-acceptance-20261208/pilot.py').read_text()
    patched = survey_pilot_source(original,corner.RECOVERY_DEADLINE_S)
    assert patched.replace('self.tick-self.started>243*NS','self.tick-self.started>45*NS')==original
    assert 'self.tick-self.pause_source_ns>2*NS' in patched


def test_route_switches_are_mutually_exclusive(monkeypatch,capsys):
    monkeypatch.setattr(sys,'argv',['runner','result','--domain','229','--box-corner-revisit','--box-loop'])
    with pytest.raises(SystemExit) as ex:
        runner.main()
    assert ex.value.code==2
    assert 'not allowed with argument' in capsys.readouterr().err


def test_runner_snapshots_revisit_passes_and_preserves_mapping_inputs(tmp_path,monkeypatch):
    output=tmp_path/'result'
    config=output/'config_snapshot'
    config.mkdir(parents=True)
    (config/'robot.scn').write_text('<scenario><robot/></scenario>')
    runtime=tmp_path/'runtime'
    rtab=runtime/'opt/ros/humble/lib/rtabmap_slam/rtabmap'
    rtab.parent.mkdir(parents=True)
    rtab.touch()
    phase2=SimpleNamespace(TOPICS=['/bluerov2/odometry'], spawn=lambda *args: args)

    def bench_main(args, *, extra_topics, snapshot_extra, **kwargs):
        snapshot_extra(config)
        assert '/bluerov2/odometry' in phase2.TOPICS
        assert runner.FLS_TOPIC in extra_topics
        assert '--box-corner-revisit' not in args
        assert json.loads((config/'live_route.json').read_text())['revisit_passes_s']=={
            key:list(bounds) for key,bounds in corner.PASSES.items()}
        mode=json.loads((config/'live_route.json').read_text())
        assert mode['truth_odom_for_postrun_scoring'] and mode['individual_loss_timeout_s']==2
        command=json.loads((config/'live_jobs.json').read_text())['opti_acoustic']
        assert command[command.index('--acoustic-voxel-m')+1]=='0.025'
        *_, pilot_env=phase2.spawn(None,[],'pilot',[])
        assert pilot_env['STAGE3_LIVE_BOX_CORNER_REVISIT']=='1'
        assert pilot_env['STAGE3_LIVE_BOX_LOOP']=='0'
        return 0

    phase2.main=bench_main
    monkeypatch.setattr(runner,'RUNTIME',runtime)
    monkeypatch.setenv('STAGE1_BRIDGE_BUILD_ROOT',str(runner.FLS_LANE))
    monkeypatch.setattr(runner.importlib.util,'spec_from_file_location',lambda *args:
                        SimpleNamespace(loader=SimpleNamespace(exec_module=lambda module: None)))
    monkeypatch.setattr(runner.importlib.util,'module_from_spec',lambda spec: phase2)
    monkeypatch.setattr(sys,'argv',['runner',str(output),'--domain','229','--box-corner-revisit'])
    assert runner.main()==0
