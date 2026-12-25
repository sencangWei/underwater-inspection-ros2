from hashlib import sha256
import json
from pathlib import Path
import sys
from types import SimpleNamespace

import pytest
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "stage3"))
import run_b0_native_timing_replay as timing


def capture(tmp, failed=True):
    source = tmp/('T5_svin2_hold_smoke_02' + ('_failed' if failed else ''))
    raw = source/'raw'
    raw.mkdir(parents=True)
    (raw/'raw_0.db3').write_bytes(b'test sqlite component')
    manifest = dict(storage_identifier='sqlite3',relative_file_paths=['raw_0.db3'],
                    topics_with_message_count=[{'topic_metadata':{'name': topic},'message_count':10}
                                               for topic in (*timing.TOPICS,*timing.FORBIDDEN)])
    (raw/'metadata.yaml').write_text(yaml.safe_dump({'rosbag2_bagfile_information':manifest}))
    summary=dict(case='T5', feedback_source='svin2', covariance_algorithm='full_target_qr',
                 completed=not failed,capture_complete=True,process_exit={'bag':0})
    return source,summary


def test_t5_requires_matching_completion_and_closed_storage(tmp_path):
    source,data=capture(tmp_path)
    timing.validate_acquisition(source,data,'T5',True)
    with pytest.raises(ValueError,match='explicitly failed'):
        timing.validate_acquisition(source,data,'T5',False)
    with pytest.raises(ValueError,match='sealed T5'):
        timing.validate_acquisition(source,dict(data,process_exit={'bag':1}),'T5',True)
    with pytest.raises(ValueError,match='requires B0'):
        timing.validate_acquisition(source,data,'B0',True)
    (source/'raw'/'raw_0.db3-wal').touch()
    with pytest.raises(ValueError,match='apparently open'):
        timing.validate_acquisition(source,data,'T5',True)


def test_t5_complete_profile_checks_all_raw_inputs(tmp_path):
    source,data=capture(tmp_path,failed=False)
    timing.validate_acquisition(source,data,'T5',False)
    with pytest.raises(ValueError,match='explicitly failed'):
        timing.validate_acquisition(source,data,'T5',True)
    meta=source/'raw'/'metadata.yaml'
    yaml_meta=yaml.safe_load(meta.read_text())
    counts=yaml_meta['rosbag2_bagfile_information']['topics_with_message_count']
    next(row for row in counts if row['topic_metadata']['name']==timing.CAMERAS[0])['message_count']=0
    meta.write_text(yaml.safe_dump(yaml_meta))
    with pytest.raises(ValueError,match='missing recorded camera'):
        timing.validate_acquisition(source,data,'T5',False)


def test_t5_sim_bias_changes_only_two_initial_priors_on_supported_sim(tmp_path):
    source, data = capture(tmp_path)
    cfg = source/'config_snapshot'
    cfg.mkdir()
    scene = cfg/'world.scn'
    scene.write_text('<scenario><glue name="stage2_comparison_support" activated="true"/></scenario>')
    original = 'imu:\n  sigma_bg: 0.03\n  sigma_ba: 0.1\n  sigma_a: 0.02\n'
    sim = dict(data, sim_imu_density=True, imu_noise_vectors=True)
    assert timing.supported_sim_bias_config(source,sim,'T5',original) == (
        'imu:\n  sigma_bg: 0.0003\n  sigma_ba: 0.005\n  sigma_a: 0.02\n')
    with pytest.raises(ValueError,match='initially supported'):
        timing.supported_sim_bias_config(source,data,'T5',original)
    with pytest.raises(ValueError,match='does not match'):
        timing.supported_sim_bias_config(source,sim,'T5',original.replace('0.03','0.04'))
    scene.write_text('<scenario><glue name="stage2_comparison_support" activated="false"/></scenario>')
    with pytest.raises(ValueError,match='initially supported'):
        timing.supported_sim_bias_config(source,sim,'T5',original)


@pytest.mark.parametrize('strict',[False,True])
def test_replay_uses_exact_topics_and_native_only_visual_switch(tmp_path,monkeypatch,strict):
    source,data=capture(tmp_path)
    binary = tmp_path/'native'
    binary.write_bytes(b'native binary test fixture')
    digest = sha256(binary.read_bytes()).hexdigest()
    (source/'summary.json').write_text(json.dumps(dict(data,svin2_sha256=digest)))
    (source/'run.log').write_text(f'START svin2 {[str(binary), "config_filename:=capture.yaml"]!r}\n')
    config=source/'config_snapshot'
    config.mkdir()
    (config/'svin2-application.yaml').touch()
    (config/'fastdds.xml').touch()
    dds = SimpleNamespace(count_subscribers=lambda _:1,count_publishers=lambda _:0,destroy_node=lambda:None)
    monkeypatch.setitem(sys.modules,'rclpy',SimpleNamespace(init=lambda **kw:None,create_node=lambda _:dds,
                                                           spin_once=lambda *a,**kw:None,try_shutdown=lambda:None))
    monkeypatch.setenv(timing.STRICT_VISUAL_TEMPORAL,'1')  # ambient setting must be scrubbed
    launched=[]
    def popen(argv,env,**kw):
        launched.append((argv,env))
        return SimpleNamespace(poll=lambda: None if argv[0]==str(binary) else 0,returncode=0)
    monkeypatch.setattr(timing.subprocess,'Popen',popen)
    ambient=[]
    def graph(argv,env,**kw):
        ambient.append(env)
        return SimpleNamespace(stdout='')
    monkeypatch.setattr(timing.subprocess,'run',graph)
    monkeypatch.setattr(timing,'peak_rss_kib',lambda _:None)
    monkeypatch.setattr(timing,'stop',lambda _:None)
    step=iter(range(0,1000,2))
    monkeypatch.setattr(timing,'time',SimpleNamespace(monotonic=lambda:next(step)))
    assert timing.replay(source,tmp_path/'output',binary,digest,219,['STAGE2_VIO_STATE_TRACE'],True,
                         case='T5',strict_visual_temporal=strict)
    (native,env),(player,p_env)=launched
    assert native[0] == str(binary)
    assert env.get(timing.STRICT_VISUAL_TEMPORAL) == ('1' if strict else None)
    assert timing.STRICT_VISUAL_TEMPORAL not in p_env and timing.STRICT_VISUAL_TEMPORAL not in ambient[0]
    assert tuple(player[player.index('--topics')+1:]) == timing.TOPICS
    assert not set(timing.TOPICS)&set(timing.FORBIDDEN)


def test_b0_prefix_is_only_available_for_six_sensor_topics(tmp_path):
    prefix = tmp_path/'subset'
    prefix.mkdir()
    rows = [dict(topic_metadata=dict(name=t), message_count=1) for t in timing.TOPICS]
    def save():
        (prefix/'metadata.yaml').write_text(yaml.safe_dump(dict(
            rosbag2_bagfile_information=dict(topics_with_message_count=rows))))
    save()
    assert timing.replay_inputs(tmp_path,'B0',False,None) == tmp_path/'raw'
    assert timing.replay_inputs(tmp_path,'B0',False,prefix) == prefix
    for case,failed in [('T5',False), ('B0',True)]:
        with pytest.raises(ValueError):
            timing.replay_inputs(tmp_path,case,failed,prefix)
    rows[0]['message_count'] = 0
    save()
    with pytest.raises(ValueError):
        timing.replay_inputs(tmp_path,'B0',False,prefix)
    rows[0]['message_count'] = 1
    rows.append(dict(topic_metadata=dict(name='/bluerov2/odometry'), message_count=1))
    save()
    with pytest.raises(ValueError):
        timing.replay_inputs(tmp_path,'B0',False,prefix)


def test_prefix_only_exception_requires_a_sealed_pillar_diagnostic(tmp_path):
    source = tmp_path/'B0_svin2_rear_pillar_survey_24_failed'
    data = dict(case='B0', feedback_source='svin2', covariance_algorithm='full_target_qr',
                completed=False, capture_complete=True, process_exit={'bag':0})
    timing.validate_acquisition(source,data,'B0',True,pillar_prefix=True)
    with pytest.raises(ValueError):
        timing.validate_acquisition(source,data,'B0',True)
    for changes in (dict(completed=True), dict(capture_complete=False), dict(process_exit={'bag':1})):
        with pytest.raises(ValueError):
            timing.validate_acquisition(source,dict(data,**changes),'B0',True,pillar_prefix=True)


@pytest.mark.parametrize('steps,accel,adaptive',
                         [(s,a,False) for s in (4,6,8,12,20) for a in (False,True)]+[(8,False,True)])
@pytest.mark.parametrize('complete',[False,True])
def test_pillar_iteration_probe_changes_only_replay_copy(tmp_path, monkeypatch, steps, accel, adaptive, complete):
    suffix = '25' if complete else '24_failed'
    source = tmp_path/f'B0_svin2_rear_pillar_survey_{suffix}'
    config = source/'config_snapshot'
    config.mkdir(parents=True)
    binary = tmp_path/'native'
    binary.write_bytes(b'fixture')
    digest = sha256(binary.read_bytes()).hexdigest()
    (source/'summary.json').write_text(json.dumps(dict(case='B0', feedback_source='svin2',
        covariance_algorithm='full_target_qr', completed=complete, capture_complete=True,
        process_exit={'bag':0}, svin2_sha256=digest)))
    (source/'run.log').write_text(f'START svin2 {[str(binary), "config_filename:=cfg"]!r}\n')
    cfg = config/'svin2-application.yaml'
    original = '  sigma_bg: 0.03\n  sigma_ba: 0.1\n  minIterations: 3\n  maxIterations: 20\n  timeLimit: 0.035\n'
    cfg.write_text(original)
    (config/'fastdds.xml').touch()
    prefix = tmp_path/'prefix'
    prefix.mkdir()
    rows = [dict(topic_metadata=dict(name=name),message_count=1) for name in timing.TOPICS]
    (prefix/'metadata.yaml').write_text(yaml.safe_dump(dict(
        rosbag2_bagfile_information=dict(topics_with_message_count=rows))))
    monkeypatch.setitem(sys.modules,'rclpy',SimpleNamespace())
    monkeypatch.setattr(timing.subprocess,'run',lambda *a,**kw:SimpleNamespace(stdout='occupied'))
    out = tmp_path/'output'
    with pytest.raises(RuntimeError,match='not empty'):
        timing.replay(source,out,binary,digest,219,['STAGE2_VIO_STATE_TRACE'],terminated_diagnostic=not complete,
                      b0_prefix=prefix,pillar_iteration_probe=steps,pillar_accel_prior=accel,
                      pillar_adaptive=adaptive)
    assert cfg.read_text() == original
    assert (out/'config_snapshot'/cfg.name).read_text() == (
        f'  sigma_bg: 0.03\n  sigma_ba: {0.002 if accel else 0.1}\n  minIterations: {4 if adaptive else steps}\n  maxIterations: {steps}\n  timeLimit: 0.035\n')
    assert json.loads((out/'command.json').read_text())['original_config_sha256']==sha256(cfg.read_bytes()).hexdigest()
    command=json.loads((out/'command.json').read_text())
    assert command.get('pillar_adaptive_min_iterations') == (4 if adaptive else None)
    if adaptive:
        for cap,prior in [(None,False),(4,False),(8,True)]:
            with pytest.raises(ValueError,match='adaptive replay requires'):
                timing.replay(source,tmp_path/'invalid',binary,digest,219,['STAGE2_VIO_STATE_TRACE'],
                              terminated_diagnostic=not complete,b0_prefix=prefix,
                              pillar_iteration_probe=cap,pillar_accel_prior=prior,pillar_adaptive=True)
        assert not (tmp_path/'invalid').exists()
        gyro = tmp_path/'gyro'
        options = dict(terminated_diagnostic=not complete, b0_prefix=prefix, pillar_gyro_prior=True)
        for cap, accel_prior, timed in [(None,False,False),(4,False,False),(8,True,False),(8,False,True)]:
            with pytest.raises(ValueError, match='gyro prior requires'):
                timing.replay(source,gyro,binary,digest,219,['STAGE2_VIO_STATE_TRACE'],**options,
                              pillar_iteration_probe=cap,pillar_accel_prior=accel_prior,pillar_adaptive=timed)
        assert not gyro.exists()
        with pytest.raises(RuntimeError,match='not empty'):
            timing.replay(source,gyro,binary,digest,219,['STAGE2_VIO_STATE_TRACE'],**options,
                          pillar_iteration_probe=8)
        assert cfg.read_text()==original
        assert (gyro/'config_snapshot'/cfg.name).read_text()==original.replace(
            'sigma_bg: 0.03','sigma_bg: 0.0002').replace('minIterations: 3','minIterations: 8').replace(
            'maxIterations: 20','maxIterations: 8')
        assert json.loads((gyro/'command.json').read_text())['pillar_sigma_bg']==0.0002


@pytest.mark.parametrize('failed,prefix,rate,seconds',[
    (False,'prefix',.5,130), (True,'prefix',.5,230),
    (False,None,.5,65), (True,None,.5,115),
    (False,'prefix',1.,65), (True,'prefix',2.,115),
])
def test_slow_prefix_playback_budget(failed,prefix,rate,seconds):
    assert timing.playback_timeout_s(failed,prefix,rate)==seconds


def test_supported_pillar_prefix_ends_before_release():
    line = '[STAGE2_BENCH_FIXTURE] source_ns=2000000000 first_imu_ns=1000000000 cutoff_ns=6500000000'
    audit = timing.audit_fixture_window(line, 5500, 1000000000, 7000000000)
    assert audit['constrained_frames'] == 1
    for bad in ('', line+'\n'+line, line.replace('2000000000', '6500000000')):
        with pytest.raises(ValueError):
            timing.audit_fixture_window(bad, 5500, 1000000000, 7000000000)
    with pytest.raises(ValueError):
        timing.audit_fixture_window(line, 5500, 1000000000, 6500000000)
    with pytest.raises(ValueError):
        timing.audit_fixture_window(line, 3000, 1000000000, 7000000000)
