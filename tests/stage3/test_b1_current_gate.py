from pathlib import Path
import sys
from types import SimpleNamespace

import pytest
import yaml

sys.path.insert(0,str(Path(__file__).resolve().parents[2] / "stage3"))
from b1_current_gate import (
    ACK_TIMEOUT_NS, EXPECTED_NED_MPS, SOURCE_CONFIG, WEAK_DEMO_NED_MPS,
    ConfirmedCurrentEnable, CurrentService, create_weak_demo_snapshot, validate_snapshot,
)
from run_b0_multiview_survey import PROFILE, b1_pinned_prefix_provenance, comparison_profile, main


class Pilot:
    def __init__(self):
        self.tick = 1_000_000_000
        self.trace = []
        self.aborted = []

    def report(self, event, **fields):
        self.trace.append((event, self.tick, fields))

    def abort(self, event, **fields):
        self.aborted.append((event, fields))


def test_current_gate_waits_for_enable_and_connected_recorder_then_applied():
    pilot = Pilot()
    sent = []
    flags = SimpleNamespace(done=False, connected=False)
    sdk_result = SimpleNamespace(success=True)
    future = SimpleNamespace(done=lambda: flags.done, result=lambda: sdk_result)
    gate = ConfirmedCurrentEnable(pilot, sent.append, lambda: flags.connected)
    requests = []

    def send(request):
        requests.append(request)
        return future

    proxy = CurrentService(SimpleNamespace(service_is_ready=lambda: True, call_async=send),gate)
    assert proxy.service_is_ready()
    assert proxy.call_async('enable') is gate and requests == ['enable']
    gate.receive(EXPECTED_NED_MPS)
    assert not gate.done() and not pilot.trace and not sent
    flags.done = True
    assert not gate.done() and not sent
    flags.connected = True
    assert not gate.done() and sent == [EXPECTED_NED_MPS]
    pilot.tick+=10
    gate.receive(EXPECTED_NED_MPS)
    assert gate.done() and gate.result() is sdk_result
    assert [x[0] for x in pilot.trace] == ['b1_current_enabled','b1_current_requested','b1_current_applied']
    assert pilot.trace[-1][2]['request_source_ns'] < pilot.trace[-1][1]


def test_missing_or_wrong_physics_ack_never_releases():
    pilot=Pilot()
    gate=ConfirmedCurrentEnable(pilot,lambda v: None,lambda: True)
    gate.future=SimpleNamespace(done=lambda: True,result=lambda: SimpleNamespace(success=True))
    assert not gate.done()
    gate.receive((0.,.31,0.))
    assert pilot.aborted[0][0]=='b1_current_vector_mismatch'
    pilot.tick+=ACK_TIMEOUT_NS+1
    assert not gate.done()
    assert pilot.aborted[-1][0]=='b1_current_apply_timeout'


def test_changed_yaml_or_rendered_flow_and_optics_rejected(tmp_path):
    condition=tmp_path/'condition.yaml'
    world=tmp_path/'world.scn'
    original=yaml.safe_load(SOURCE_CONFIG.read_text())
    condition.write_text(yaml.safe_dump(dict(original,camera_profile='720p')))
    xml=('<scenario><environment><ocean><water jerlov=".1"/><current type="uniform">'
         '<velocity xyz="0.0 0.3 0"/><ros_subscriber velocity="/stage1/current/velocity"/>'
         '</current></ocean></environment></scenario>')
    world.write_text(xml)
    validate_snapshot(tmp_path)
    world.write_text(xml.replace('0.3','0.2'))
    with pytest.raises(ValueError,match='physics handoff'):
        validate_snapshot(tmp_path)
    world.write_text(xml.replace('jerlov=".1"','jerlov=".2"'))
    with pytest.raises(ValueError,match='optical'):
        validate_snapshot(tmp_path)
    condition.write_text(yaml.safe_dump(dict(original,jerlov=.20)))
    with pytest.raises(ValueError,match='canonical clear water'):
        validate_snapshot(tmp_path)


def test_weak_demo_applies_only_with_explicit_profile_and_its_exact_ack(tmp_path):
    (tmp_path/'condition.yaml').write_text(SOURCE_CONFIG.read_text())
    (tmp_path/'world.scn').write_text(
        '<scenario><environment><ocean><water jerlov=".1"/><current type="uniform">'
        '<velocity xyz="0 0.30 0"/><ros_subscriber velocity="/stage1/current/velocity"/>'
        '</current></ocean></environment></scenario>')
    create_weak_demo_snapshot(tmp_path)
    with pytest.raises(ValueError,match='explicitly requested'):
        validate_snapshot(tmp_path)
    assert validate_snapshot(tmp_path,allow_weak_demo=True)==WEAK_DEMO_NED_MPS
    sent=[]
    pilot=Pilot()
    gate=ConfirmedCurrentEnable(pilot,sent.append,lambda:True,WEAK_DEMO_NED_MPS)
    gate.future=SimpleNamespace(done=lambda:True,result=lambda:SimpleNamespace(success=True))
    assert not gate.done() and sent==[WEAK_DEMO_NED_MPS]
    gate.receive(EXPECTED_NED_MPS)
    assert not gate.done() and pilot.aborted[0][0]=='b1_current_vector_mismatch'
    gate.receive(WEAK_DEMO_NED_MPS)
    assert gate.done()


@pytest.mark.parametrize('flags', [[], [
    '--flat-avoidance','--flat-swept-clearance','--flat-known-fixture',
    '--pipe-camera-height','720','--pipe-demo-paced-build','unused.json','--pipe-bay-light-recording',
]])
def test_b1_requires_explicit_full_raw_known_fixture(monkeypatch,capsys,flags):
    monkeypatch.setattr(sys,'argv',['run_b0_multiview_survey.py','--b1',*flags])
    with pytest.raises(SystemExit) as error:
        main()
    assert error.value.code == 2
    assert 'requires --flat-known-fixture and full raw stereo recording' in capsys.readouterr().err


@pytest.mark.parametrize('case',['B0','B1','T5'])
def test_existing_profiles_unchanged_without_new_b1_opt_in(case):
    assert comparison_profile(case,False) == PROFILE
    if case == 'B1':
        assert comparison_profile(case,True) == (*PROFILE,'--bench-pinned-prefix')
    else:
        with pytest.raises(ValueError,match='only in B1'):
            comparison_profile(case,True)


def test_b1_native_constraint_provenance_requires_physical_glue(tmp_path):
    world = tmp_path/'world.scn'
    scenario = ('<scenario><glue name="stage2_comparison_support" activated="true">'
                '<first_body name="bluerov2/base_link"/><second_body name="fixture_anchor/base_link"/>'
                '<ros_service topic="/stage2_comparison/support"/></glue></scenario>')
    world.write_text(scenario)
    proof = b1_pinned_prefix_provenance(world,'cand')
    assert proof['build_sha256'] == 'cand'
    assert proof['prefix_from_first_imu_source_ns'] == 3_000_000_000
    assert proof['expected_source_marker'] == '[STAGE2_BENCH_FIXTURE]'
    world.write_text(scenario.replace('activated="true"','activated="false"'))
    with pytest.raises(ValueError,match='physical startup fixture'):
        b1_pinned_prefix_provenance(world,'cand')


@pytest.mark.parametrize('extra', [
    ['--pipe-full-qr-build','unused-qr.json'],
    ['--t5','--pipe-full-qr-build','unused-qr.json'],
    ['--b1'],
])
def test_b1_pinned_prefix_cli_must_have_b1_and_provenance(monkeypatch,capsys,extra):
    args = ['--flat-avoidance','--flat-swept-clearance','--flat-known-fixture',
            '--pipe-camera-height','720','--pipe-demo-paced-build','unused.json']
    monkeypatch.setattr(sys,'argv',['run_b0_multiview_survey.py','--b1-bench-pinned-prefix',*args,*extra])
    with pytest.raises(SystemExit) as error:
        main()
    assert error.value.code == 2
    assert 'requires --b1 and the pinned --pipe-full-qr-build' in capsys.readouterr().err
