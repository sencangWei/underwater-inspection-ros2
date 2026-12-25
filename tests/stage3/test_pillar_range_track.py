from pathlib import Path
import sys
import numpy as np
import pytest

sys.path.insert(0,str(Path(__file__).resolve().parents[2] / "stage3"))
from pillar_range_track import SweepObserver,SweepClock,PierTrack,vertical_return


def wall(x,y):
    return np.column_stack([np.full(50,x),np.full(50,y),np.linspace(-2,-3,50)])


def test_flat_and_sparse_hits_cannot_lock():
    tr=PierTrack()
    for stamp in range(180):
        tr.observe(stamp,wall(1,stamp*.01))
    assert tr.anchor is None
    assert vertical_return(wall(1,0)[:10]) is None
    assert vertical_return(np.zeros((40,3))) is None
    with pytest.raises(ValueError):
        tr.observe(179,wall(1,0))


def test_only_prior_can_move_scan_and_transfer_is_continuous():
    observer=SweepObserver()
    for i,a in enumerate(np.linspace(0,2*np.pi,200)):
        observer.predict(105+i*.25,i,wall(3+.6*np.cos(a),.6*np.sin(a)))
    np.testing.assert_allclose(observer.track.anchor,[3,0,.6],atol=1e-6)
    prior=observer.predict(200,201,wall(3.65,0))
    np.testing.assert_allclose(prior,[0,0],atol=1e-6)
    np.testing.assert_allclose(observer.shift,[-.005,0],atol=1e-6)
    for i,t in enumerate([201,390,414]):
        np.testing.assert_allclose(observer.predict(t,202+i,wall(7,1)),[-.005,0],atol=1e-6)
    assert observer.track.anchor is None


def test_pilot_clock_causal_and_partial(tmp_path):
    path=tmp_path/'pilot.jsonl'
    clock=SweepClock(path)
    assert clock.elapsed(0)<0
    path.write_text('{"event":"task_started","source_ns":10}\n{"event":"tracking_loss","source_ns":20}\n{"event":"tracking_resumed",')
    assert clock.elapsed(15)==5e-9
    assert clock.elapsed(22)==1e-8
    with path.open('a') as out:
        out.write('"source_ns":25,"pause_ns":5}\n')
    assert clock.elapsed(30)==1.5e-8
