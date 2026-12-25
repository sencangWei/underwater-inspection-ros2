import json
from pathlib import Path
import sys

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "stage3"))
import run_t2_sector_capture as capture


def test_viewpoint_delta_holds_through_middle_epoch_and_smoothly_returns():
    offset = (-.4, .8)
    start, hold, release, stop = capture.VIEWPOINT_TIMES_S
    assert capture.viewpoint_delta(start, offset) == (0., 0.)
    assert capture.viewpoint_delta(stop, offset) == (0., 0.)
    assert capture.viewpoint_delta((start+hold)/2., offset) == pytest.approx((-.2,.4))
    assert capture.viewpoint_delta((release+stop)/2., offset) == pytest.approx((-.2,.4))
    assert hold == capture.STAGED_SECTOR[1][0]
    assert release == capture.STAGED_SECTOR[2][0]
    for tick in (hold, 23.14, 25.01, release):
        assert capture.viewpoint_delta(tick, offset) == offset
    for tick in (start,hold,release,stop):
        dt = 1e-6
        gradient = (np.array(capture.viewpoint_delta(tick+dt,offset))-
                    np.array(capture.viewpoint_delta(tick-dt,offset)))/(2*dt)
        assert np.linalg.norm(gradient) < 1e-6


def test_capture_records_viewpoint_without_changing_sectors_or_schedule(monkeypatch,tmp_path):
    out = tmp_path/'capture'
    monkeypatch.setattr(sys,'argv',['capture',str(out),'--staged','--viewpoint-offset-ne-m','-.4','.8'])

    def prepare(source, output, sectors, *, viewpoint_offset):
        assert source == capture.SOURCE and output == out
        assert sectors == {'reference': (-32,16), 'staged': (-32,16)}
        assert viewpoint_offset == (-.4,.8)
        return 40.

    def acquire(_, duration, domain, sectors, schedule):
        assert duration == 40. and domain == 218
        assert schedule == capture.STAGED_SECTOR
        return 0, []

    monkeypatch.setattr(capture,'prepare',prepare)
    monkeypatch.setattr(capture,'acquire',acquire)
    capture.main()
    fixture = json.loads((out/'acquisition.json').read_text())['fixture_viewpoint_experiment']
    assert fixture['offset_world_north_east_m'] == [-.4,.8]
    assert fixture['transition_task_s'] == [18.9,22.2,29.,34.]
    assert fixture['tested_schedule'] == [list(x) for x in capture.STAGED_SECTOR]


@pytest.mark.parametrize('arguments',[
    ['--viewpoint-offset-ne-m','1','0'],
    ['--staged','--extend-first-staged-dwell','--viewpoint-offset-ne-m','1','0'],
    ['--staged','--viewpoint-offset-ne-m','0','0'],
    ['--staged','--viewpoint-offset-ne-m','nan','0'],
])
def test_capture_refuses_confounded_or_invalid_viewpoint(monkeypatch,tmp_path,arguments):
    out = tmp_path/'capture'
    monkeypatch.setattr(sys,'argv',['capture',str(out),*arguments])
    with pytest.raises(SystemExit) as err:
        capture.main()
    assert err.value.code == 2
    assert not out.exists()


def test_upper_experiment_changes_only_one_mechanical_turnaround(monkeypatch,tmp_path):
    out = tmp_path/'capture'
    monkeypatch.setattr(sys,'argv',['capture',str(out),'--staged','--extend-middle-upper-bound'])

    def prepare(source, output, sectors):
        assert source == capture.SOURCE and output == out
        assert sectors == {'reference': (-32,16), 'staged': (-32,16)}
        return 40.

    def acquire(_, duration, domain, sectors, schedule):
        assert duration == 40. and domain == 218
        assert schedule == ((15.,-63,1),(22.2,-84,-12),(29.,-120,-56))
        return 0, []

    monkeypatch.setattr(capture,'prepare',prepare)
    monkeypatch.setattr(capture,'acquire',acquire)
    capture.main()
    record = json.loads((out/'acquisition.json').read_text())
    assert record['fixture_turnaround_experiment'] == dict(original_middle_upper_bin=-20,
        tested_schedule=[[15.,-63,1],[22.2,-84,-12],[29.,-120,-56]])


@pytest.mark.parametrize('arguments',[
    ['--extend-middle-upper-bound'],
    ['--staged','--extend-middle-upper-bound','--extend-first-staged-dwell'],
    ['--staged','--extend-middle-upper-bound','--viewpoint-offset-ne-m','-.4','.8'],
])
def test_upper_experiment_refuses_combined_treatment(monkeypatch,tmp_path,arguments):
    out = tmp_path/'capture'
    monkeypatch.setattr(sys,'argv',['capture',str(out),*arguments])
    with pytest.raises(SystemExit) as err:
        capture.main()
    assert err.value.code == 2
    assert not out.exists()
