from pathlib import Path
import socket
import sys
from types import SimpleNamespace

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "stage3"))
from pillar_guard_control import Correction, command, configure, endpoint


def packet(stamp=100, xy=(.003, .004)):
    return command(dict(stamp=stamp, gate='confirmed', shift_m=xy), 'sim')


def test_fails_closed():
    state = Correction()
    for raw in [b'{}', b'not-json', packet(101), packet(xy=(.006,0)),
                packet().replace(b'0.003', b'NaN'), packet(xy=(.031,0))]:
        assert not state.accept(raw, 'sim', 100)
    assert not state.accept(packet(), 'sim', 601_000_000)
    assert not state.accept(packet(), 'other', 100)
    assert state.accept(packet(), 'sim', 100)
    assert not state.accept(packet(), 'sim', 100)
    np.testing.assert_allclose(state.value('sim',100), [.003,-.004])
    for epoch, stamp in [('other',100), ('sim',1_700_000_000), ('sim',99)]:
        np.testing.assert_array_equal(state.value(epoch, stamp), np.zeros(2))


def test_nonblocking_pilot_copy_and_timeout(tmp_path):
    pose = np.array([1., 2., 3., 0., 0., 0.])
    planar = pose.copy()
    planar[2] = 2.5
    t = 123_000_000_000
    node = SimpleNamespace(position=SimpleNamespace(compute_control=lambda t,p,v,dt: p),
                           started=0, tick=t, loss_count=0, finished=None,
                           admitted=lambda: (pose,None,10), health={10:dict(clock_map_id='sim')},
                           anchor=np.zeros(4), report=lambda *a,**kw: None)
    configure(node, tmp_path, lambda a,p: p[2] == 3.)
    call = lambda: node.position.compute_control(None,planar,None,.02)
    np.testing.assert_array_equal(call(), planar)
    with socket.socket(socket.AF_UNIX,socket.SOCK_DGRAM) as sender:
        sender.sendto(packet(t),endpoint(tmp_path))
    np.testing.assert_allclose(call(), [1.003,1.996,2.5,0,0,0])
    np.testing.assert_array_equal(pose[:3], [1,2,3])
    np.testing.assert_array_equal(planar[:3], [1,2,2.5])
    node.loss_count = 1
    np.testing.assert_array_equal(call(), planar)
    node.loss_count = 0
    node.tick += 2_000_000_000
    np.testing.assert_array_equal(call(), planar)


def test_new_scan_does_not_restart_final_fade():
    state = Correction()
    start = 201_770_000_000
    assert state.accept(packet(start), 'sim', start)
    for elapsed in (202., 202.93, 203.04, 203.10, 204., 204.10):
        tick = round(elapsed*1e9)
        if elapsed in (203.10, 204.10):
            assert state.accept(packet(tick-230_000_000), 'sim', tick)
        np.testing.assert_allclose(state.for_pilot('sim',tick,elapsed),
                                   np.array([.003,-.004])*max(0.,(204.-elapsed)/2))
