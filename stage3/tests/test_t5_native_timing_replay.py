from hashlib import sha256
import json
from pathlib import Path
import sys
from types import SimpleNamespace

import pytest
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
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
