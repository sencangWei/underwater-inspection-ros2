from pathlib import Path
from types import SimpleNamespace
import sys

import pytest
pytest.importorskip('rclpy')
sys.path.insert(0,str(Path(__file__).resolve().parents[2] / "stage3"))
from live_pillar_cloud import PillarCloud


def test_only_exact_stereo_pose_and_epoch_are_joined_once():
    jobs=[]
    worker=SimpleNamespace(submit=lambda fn,stamp,packet: jobs.append((stamp,packet)))
    node=SimpleNamespace(interval_ns=1_000_000_000,samples={},last=0,pending=None,epoch=None,worker=worker,write=None)
    t=2_000_000_000
    keys=[(s,k) for s in ('left','right') for k in ('image_color','camera_info')]+['pose']
    for key in keys:
        PillarCloud.receive(node,key,'value',t)
    PillarCloud.receive(node,'epoch','a',t+1)
    assert not jobs
    PillarCloud.receive(node,'epoch','a',t)
    assert [j[0] for j in jobs]==[t]
    for key in keys:
        PillarCloud.receive(node,key,'value',t)
        PillarCloud.receive(node,key,'value',t*2)
    with pytest.raises(RuntimeError,match='epoch'):
        PillarCloud.receive(node,'epoch','b',t*2)
    assert len(jobs)==1


def test_half_second_writer_and_stream_watermark(tmp_path,monkeypatch):
    import json
    import probability_stream
    from stereo_rig import cloud_interval_ns
    assert cloud_interval_ns(tmp_path)==1_000_000_000
    for name in ('config_snapshot','fls_cloud','stereo_cloud'):
        (tmp_path/name).mkdir()
    (tmp_path/'config_snapshot/b0_stereo_2hz').touch()
    jobs=[]
    node=SimpleNamespace(interval_ns=cloud_interval_ns(tmp_path),samples={},last=0,
                         pending=None,epoch=None,write=None,
                         worker=SimpleNamespace(submit=lambda fn,t,p: jobs.append(t)))
    for t in (1_000_000_000,1_400_000_000,1_500_000_000):
        for key in range(5):
            PillarCloud.receive(node,key,'value',t)
        PillarCloud.receive(node,'epoch','a',t)
    assert jobs==[1_000_000_000,1_500_000_000]
    fls=tmp_path/'fls_cloud'
    stamps=[1_000_000_000,1_500_000_000,1_750_000_000]
    (fls/'status.json').write_text(json.dumps(dict(latest=stamps[-1])))
    (fls/'sweep_shadow.jsonl').write_text(''.join(
        json.dumps(dict(stamp=t,shift=[0,0]))+'\n' for t in stamps))
    for t in stamps:
        (fls/f'{t}.npz').touch()
    (tmp_path/'stereo_cloud/1000000000.npz').touch()
    def complete(_):
        (tmp_path/'stereo_cloud/1500000000.npz').touch()
        (tmp_path/'summary.json').touch()
    monkeypatch.setattr(probability_stream.time,'sleep',complete)
    seq=[(t,k) for t,k,*_ in probability_stream.events(tmp_path,True,live_pillar=True)]
    assert seq==sorted(seq) and len(seq)==5
