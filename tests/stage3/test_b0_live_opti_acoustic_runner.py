from xml.etree import ElementTree as ET
from pathlib import Path
import sys

sys.path.insert(0,str(Path(__file__).resolve().parents[2] / "stage3"))
from live_opti_acoustic_survey_reference import RECOVERY_DEADLINE_S, survey_pilot_source
from run_b0_live_opti_acoustic import FLS_TOPIC, ROOT, disable_water_particles, install_sonar


def test_native_fls_replaces_legacy_scanner(tmp_path):
    base='<scenario><robot><sensor name="msis" type="msis"/></robot></scenario>'
    path=tmp_path/'robot.scn'
    path.write_text(base)
    install_sonar(path)
    result=ET.parse(path).getroot()
    robot=result.find('robot')
    fls=robot.find("sensor[@type='fls']")
    assert fls.find('link').attrib['name']=='base_link'
    assert fls.find('ros_publisher').attrib['topic']+'/image'==FLS_TOPIC
    assert robot.findall("sensor")==[fls]


def test_longer_bench_does_not_loosen_an_individual_tracking_loss():
    path=ROOT/'evidence/phase2/stage2-acceptance-20261208/pilot.py'
    original=path.read_text()
    patched=survey_pilot_source(original)
    assert patched.replace(f'self.tick-self.started>{RECOVERY_DEADLINE_S}*NS','self.tick-self.started>45*NS')==original
    assert 'self.tick-self.pause_source_ns>2*NS' in patched


def test_global_map_backend_presets_leave_visual_default_unchanged():
    from argparse import Namespace
    from run_b0_live_opti_acoustic import resolve_global_map_backend

    def backend_namespace(**overrides):
        values = dict(
            global_map_backend="visual_rtab", sonar_profile="echo_omniscan3d",
            echo_pose_graph=False, echo_pose_graph_feedback=False,
            echo_pose_graph_rtab_links=None, echo_pose_graph_omni_scans=False,
            echo_loop_yaw=None, echo_loop_max_translation_correction_m=None,
            echo_loop_max_rotation_correction_rad=None,
            map_fusion_echo_hold_timeout_s=None, echo_rtab_node_tolerance_s=None,
            map_fusion_echo_weight=None, rtabmap_linear_update=None,
            echo_rtab_link_min_interval_s=None, rtabmap_omp_threads=None,
            blind_round_trip=False, blind_goal=None, rtabmap_max_nodes=None,
            rtabmap_update_error=None, echo_loop_max_candidates=None)
        values.update(overrides)
        return Namespace(**values)

    visual = backend_namespace()
    resolve_global_map_backend(visual)
    assert visual.echo_pose_graph is False
    assert visual.echo_pose_graph_feedback is False
    assert not visual.echo_pose_graph_rtab_links
    assert visual.echo_pose_graph_omni_scans is False
    assert visual.echo_loop_yaw is None
    assert visual.echo_loop_max_translation_correction_m is None
    assert visual.echo_loop_max_rotation_correction_rad is None
    assert visual.map_fusion_echo_hold_timeout_s is None
    assert visual.echo_rtab_node_tolerance_s is None
    assert visual.map_fusion_echo_weight == 0.5
    assert visual.rtabmap_linear_update is None
    assert visual.echo_rtab_link_min_interval_s is None
    assert visual.rtabmap_omp_threads is None
    assert visual.rtabmap_max_nodes is None
    blind = backend_namespace(global_map_backend="sonar_graph",
                              blind_goal=[7.0, 0.2])
    resolve_global_map_backend(blind)
    assert blind.rtabmap_max_nodes == 60
    assert blind.rtabmap_update_error == 0.05
    assert blind.map_fusion_echo_weight == 0.0

    sonar = backend_namespace(global_map_backend="sonar_graph")
    resolve_global_map_backend(sonar)
    assert sonar.echo_pose_graph is True
    assert sonar.echo_pose_graph_feedback is True
    assert sonar.echo_pose_graph_rtab_links is True
    assert sonar.echo_pose_graph_omni_scans is True
    assert sonar.echo_loop_yaw is True
    assert sonar.echo_loop_max_translation_correction_m == 0.30
    assert sonar.echo_loop_max_rotation_correction_rad == 0.15
    assert sonar.map_fusion_echo_hold_timeout_s == 10.0
    assert sonar.echo_rtab_node_tolerance_s == 0.60
    assert sonar.map_fusion_echo_weight == 1.0
    assert sonar.rtabmap_linear_update == 0.001
    assert sonar.echo_rtab_link_min_interval_s == 2.0
    rt = backend_namespace(global_map_backend="sonar_graph",
                           blind_round_trip=True)
    resolve_global_map_backend(rt)
    assert rt.echo_rtab_link_min_interval_s == 5.0
    assert rt.rtabmap_omp_threads == 2
    assert sonar.rtabmap_omp_threads == 4
    assert sonar.echo_loop_max_candidates == 24

    explicit = backend_namespace(
        global_map_backend="sonar_graph", sonar_profile="legacy",
        map_fusion_echo_weight=0.25, echo_loop_yaw=False,
        echo_loop_max_translation_correction_m=0.2,
        map_fusion_echo_hold_timeout_s=3.0,
        echo_rtab_node_tolerance_s=0.4, rtabmap_linear_update=0.02,
        echo_rtab_link_min_interval_s=0.5)
    resolve_global_map_backend(explicit)
    assert explicit.echo_pose_graph_omni_scans is False
    disabled_links = backend_namespace(global_map_backend="sonar_graph",
                                       echo_pose_graph_rtab_links=False)
    resolve_global_map_backend(disabled_links)
    assert disabled_links.echo_pose_graph is True
    assert disabled_links.echo_pose_graph_rtab_links is False
    assert explicit.echo_loop_yaw is False
    assert explicit.echo_loop_max_translation_correction_m == 0.2
    assert explicit.echo_loop_max_rotation_correction_rad == 0.15
    assert explicit.map_fusion_echo_hold_timeout_s == 3.0
    assert explicit.echo_rtab_node_tolerance_s == 0.4
    assert explicit.map_fusion_echo_weight == 0.25
    assert explicit.rtabmap_linear_update == 0.02
    assert explicit.echo_rtab_link_min_interval_s == 0.5


def test_yaml_capabilities_select_profiles_without_name_checks():
    import sonar_hardware as hardware
    from run_b0_live_opti_acoustic import profile_for_capability

    assert profile_for_capability("native_fls_orbit") == "legacy"
    assert profile_for_capability("svini2_sonar_factors") == "echo_omniscan3d"
    assert hardware.profile_capabilities("legacy") == {"native_fls_orbit": True}
    assert hardware.profile_capabilities("echo_omniscan3d") == {"svini2_sonar_factors": True}


def test_disable_water_particles_updates_snapshot(tmp_path):
    scene = '<scenario><environment><ocean><water jerlov="0.1"/><particles enabled="true"/></ocean></environment></scenario>'
    (tmp_path / 'world.scn').write_text(scene)
    disable_water_particles(tmp_path)
    root = ET.parse(tmp_path / 'world.scn').getroot()
    assert root.find('./environment/ocean/particles').attrib['enabled'] == 'false'
    assert root.find('./environment/ocean/water').attrib['jerlov'] == '0.1'


def test_enable_imu_propagated_state_updates_snapshot(tmp_path):
    from run_b0_live_opti_acoustic import enable_imu_propagated_state
    (tmp_path / 'svin2-application.yaml').write_text(
        'publishing_options:\n  publishImuPropagatedState: false\n  publish_rate: 10\n')
    enable_imu_propagated_state(tmp_path)
    assert '  publishImuPropagatedState: true\n' in (tmp_path / 'svin2-application.yaml').read_text()


def test_apply_water_jerlov_updates_scene_and_condition(tmp_path):
    import yaml
    from run_b0_live_opti_acoustic import apply_water_jerlov

    (tmp_path / "world.scn").write_text(
        "<scenario><environment><ocean><water density=\"1031.0\" jerlov=\"0.1\" />"
        "</ocean></environment></scenario>")
    (tmp_path / "condition.yaml").write_text(
        yaml.safe_dump({"case": "B0", "jerlov": 0.1, "current": {"ned_mps": [0, 0, 0]}}))
    apply_water_jerlov(tmp_path, None)
    assert 'jerlov="0.1"' in (tmp_path / "world.scn").read_text()
    apply_water_jerlov(tmp_path, 0.2)
    assert 'jerlov="0.2"' in (tmp_path / "world.scn").read_text()
    cond = yaml.safe_load((tmp_path / "condition.yaml").read_text())
    assert cond["jerlov"] == 0.2
    assert cond["water_override"] == {"base_case": "B0", "jerlov": 0.2}
    try:
        apply_water_jerlov(tmp_path, 1.5)
    except ValueError:
        pass
    else:
        raise AssertionError("expected invalid jerlov rejection")


def test_write_blind_goal_assets_creates_free_prior_and_single_goal(tmp_path):
    import json
    import numpy as np
    from run_b0_live_opti_acoustic import write_blind_goal_assets

    base, path = write_blind_goal_assets(tmp_path, [7.0, 0.2], resolution=0.1, margin=1.0)
    with np.load(base) as data:
        grid = data["grid"]
        assert (grid == 100).any()
        assert (grid == 0).any()
        assert data["frame"] == "stage3_map"
        assert list(data["origin"][:2]) == [-1.0, -1.0]
        assert data["resolution"] == 0.1
        assert grid.shape == (22, 90)
        # main pillar safety-corridor centre (stage3 x=3.85, y=0) is excluded
        ix = int((3.85 + 1.0) / 0.1)
        iy = int((0.0 + 1.0) / 0.1)
        assert grid[iy, ix] == 100
        # blind goal itself is in free space
        gx = int((7.0 + 1.0) / 0.1)
        gy = int((0.2 + 1.0) / 0.1)
        assert grid[gy, gx] == 0
    doc = json.loads(path.read_text())
    assert doc["path_xy"] == [[7.0, 0.2]]
    assert doc["blind_goal"] is True
    _, round_path = write_blind_goal_assets(tmp_path / "rt", [7.0, 0.2],
                                            resolution=0.1, margin=1.0,
                                            round_trip=True)
    round_doc = json.loads(round_path.read_text())
    assert round_doc["goals"] == [[7.0, 0.2], [0.0, 0.0]]
    assert round_doc["round_trip"] is True
    try:
        write_blind_goal_assets(tmp_path, [1.0, 2.0], margin=0.0)
    except ValueError:
        pass
    else:
        raise AssertionError("expected invalid margin rejection")


def test_blind_goal_planning_volume_has_certified_055_path(tmp_path):
    import numpy as np
    sys.path.insert(0, str(ROOT / 'stage4'))
    from volume_planner import CertifiedSpace, Volume
    from run_b0_live_opti_acoustic import (write_blind_goal_assets,
                                           write_blind_planning_volume)
    base, _ = write_blind_goal_assets(tmp_path, [7.0, 0.2])
    vol_path = write_blind_planning_volume(tmp_path, base)
    v = Volume.read(vol_path)
    cs = CertifiedSpace(v, 0.55)
    start, goal = [0.0, 0.0, 2.1], [7.0, -0.2, 2.1]
    assert cs.contains(start) and cs.contains(goal)
    path = cs.plan(start, goal, fixed_depth=True)
    assert len(path) >= 2
    assert all(cs.edge_free(a, b) for a, b in zip(path, path[1:]))


def test_blind_goal_planning_volume_aligns_with_base_grid(tmp_path):
    import numpy as np
    sys.path.insert(0, str(ROOT / 'stage4'))
    from volume_planner import Volume
    from run_b0_live_opti_acoustic import (write_blind_goal_assets,
                                           write_blind_planning_volume)
    base, _ = write_blind_goal_assets(tmp_path, [7.0, 0.2], resolution=0.1, margin=1.0)
    v = Volume.read(write_blind_planning_volume(tmp_path, base))
    with np.load(base) as data:
        grid, res, origin = data["grid"], float(data["resolution"]), data["origin"]
    height, width = grid.shape
    xs = origin[0] + (np.arange(width) + .5) * res
    east = -(origin[1] + (np.arange(height) + .5) * res)
    ix = np.floor((xs - v.origin[0]) / res).astype(int)
    iy = np.floor((east - v.origin[1]) / res).astype(int)
    assert ((ix >= 0) & (ix < v.voxels.shape[0])).all()
    assert ((iy >= 0) & (iy < v.voxels.shape[1])).all()
    rows = v.voxels[np.ix_(ix, iy)][:, :, 10].T
    assert np.array_equal(rows == 0, grid == 0)


def test_feedback_patch_compiles_and_adds_pair_grace_diagnostics():
    from contour_survey_reference import PHASE2
    from live_opti_acoustic_survey_reference import survey_pilot_source

    original = (PHASE2 / "pilot.py").read_text()
    patched = survey_pilot_source(original, feedback_patch=True)
    compile(patched, str(PHASE2 / "pilot.py"), "exec")
    assert "admit_cause" in patched
    assert "pair_pending" in patched
    assert "pair_grace_count" in patched
    assert "cause=self.admit_cause" in patched
    assert "self.last_xy_yaw" in patched
    assert "GOAL_HOLD_DEADBAND_M" in patched
    assert "GOAL_HOLD_ENTER_M" in patched
    assert "self.att_integral" in patched
    assert "self.send(*xy,z,yaw,tx,ty)" in patched
    assert "blind_goal_not_reached" in patched
    assert "self.tick-self.pause_source_ns>(8 if" in patched


def test_live_replanner_falls_back_when_live_overlay_blocks_pose_or_goal():
    src = (ROOT / "src/b0/adapters/ros2/nav2_replanner_node.py").read_text()
    assert "pose_unsafe_live" in src
    assert "goal_unsafe_live" not in src
    assert "self.fallback_to_base(fallback_reason, g)" in src
    assert "slab_pose_ignore_radius" in src
    node_src = (ROOT / "src/b0/adapters/ros2/echo_pose_graph_node.py").read_text()
    assert "rtab_link_min_interval_s" in node_src
    assert "rtab_links_throttled" in node_src


def test_wide_blind_corridor_survey_schedule(monkeypatch):
    import importlib
    import math
    import numpy as np
    sys.path.insert(0, str(ROOT / "stage3"))
    monkeypatch.setenv("STAGE3_WIDE_BLIND_CORRIDOR", "1")
    sys.modules.pop("live_opti_acoustic_wide_survey", None)
    try:
        survey = importlib.import_module("live_opti_acoustic_wide_survey")
        assert len(survey.WAYPOINTS_LOCAL) == 12
        assert survey.DWELL_S == 7.0
        dwells = [event for event in survey._SCHEDULE if event[2] == "dwell"]
        assert len(dwells) == 10
        anchor = np.array([0.0, 0.0, 2.502, 0.0])
        # First station (0.40, -2.20) looks back at the start pose.
        look_back = survey.reference(anchor, dwells[0][0] + 0.05)
        assert abs(look_back[3] - math.atan2(2.20, -0.40)) < 0.1
        # Station at (1.29, -4.56) faces the next station due east; the dwell
        # sways the yaw and sweeps depth once per dwell.
        t5 = dwells[5][0] + 0.05
        start = survey.reference(anchor, t5)
        peak_depth = survey.reference(anchor, t5 + survey.DWELL_S / 2)
        sway = survey.reference(anchor, t5 + survey.DWELL_S / 8)
        assert peak_depth[2] > 2.502 + survey.DOWN_M + 0.3
        assert abs(sway[3] - start[3]) > 0.2
        assert abs(math.atan2(math.sin(start[3]), math.cos(start[3]))) < 0.1
        station = survey.WAYPOINTS_LOCAL[6]
        assert survey.within_corridor(anchor, [station[0], station[1], 2.502 + survey.DOWN_M, 0.0])
    finally:
        sys.modules.pop("live_opti_acoustic_wide_survey", None)
