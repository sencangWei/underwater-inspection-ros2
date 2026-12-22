from xml.etree import ElementTree as ET
from pathlib import Path
import sys

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from live_opti_acoustic_survey_reference import RECOVERY_DEADLINE_S, survey_pilot_source
from run_b0_live_opti_acoustic import FLS_TOPIC, ROOT, install_sonar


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

    visual = Namespace(
        global_map_backend="visual_rtab", sonar_profile="echo_omniscan3d",
        echo_pose_graph=False, echo_pose_graph_feedback=False,
        echo_pose_graph_rtab_links=False, echo_pose_graph_omni_scans=False,
        map_fusion_echo_weight=None)
    resolve_global_map_backend(visual)
    assert visual.echo_pose_graph is False
    assert visual.echo_pose_graph_feedback is False
    assert visual.echo_pose_graph_rtab_links is False
    assert visual.echo_pose_graph_omni_scans is False
    assert visual.map_fusion_echo_weight == 0.5

    sonar = Namespace(
        global_map_backend="sonar_graph", sonar_profile="echo_omniscan3d",
        echo_pose_graph=False, echo_pose_graph_feedback=False,
        echo_pose_graph_rtab_links=False, echo_pose_graph_omni_scans=False,
        map_fusion_echo_weight=None)
    resolve_global_map_backend(sonar)
    assert sonar.echo_pose_graph is True
    assert sonar.echo_pose_graph_feedback is True
    assert sonar.echo_pose_graph_rtab_links is True
    assert sonar.echo_pose_graph_omni_scans is True
    assert sonar.map_fusion_echo_weight == 1.0

    explicit = Namespace(
        global_map_backend="sonar_graph", sonar_profile="legacy",
        echo_pose_graph=False, echo_pose_graph_feedback=False,
        echo_pose_graph_rtab_links=False, echo_pose_graph_omni_scans=False,
        map_fusion_echo_weight=0.25)
    resolve_global_map_backend(explicit)
    assert explicit.echo_pose_graph_omni_scans is False
    assert explicit.map_fusion_echo_weight == 0.25
