from math import radians
from pathlib import Path
import sys

import numpy as np

sys.path.insert(0,str(Path(__file__).resolve().parents[2] / "stage3"))
from live_opti_acoustic_entry_corner_transfer import (NS, SLOW_Y_SPEC, SLOW_Y_PASSES, SLOW_Y_TASK_SECONDS,
    YSettle, first_ready_route_age, reference_y_first_ready, reference_y_repeat, within_corridor)


ANCHOR = np.array([-5.15,0.,2.5,.17])


def test_only_stationary_wait_and_sweep_durations_change_spatial_route():
    assert SLOW_Y_TASK_SECONDS==70.
    assert SLOW_Y_SPEC['dwell_active_s']=={'y_reference':(9.,13.),'y_query':(36.,43.)}
    assert SLOW_Y_PASSES['x_transfer']==(24.,29.)
    assert SLOW_Y_PASSES['x_station']==(29.,34.)
    starts = {'y_reference':11.,'y_query':42.7}
    for t in np.linspace(0.,70.,701):
        received = {key:start for key,start in starts.items() if start<=t}
        value = reference_y_first_ready(ANCHOR,t,received,profile=SLOW_Y_SPEC)
        old = reference_y_repeat(ANCHOR,first_ready_route_age(t,SLOW_Y_SPEC))
        np.testing.assert_array_equal(value[:3],old[:3])
        assert within_corridor(ANCHOR,value)
    for end in (22.,52.):
        left,right = (reference_y_first_ready(ANCHOR,end+dt,starts,profile=SLOW_Y_SPEC)[3] for dt in (-1e-5,1e-5))
        assert abs(left-right)<1e-8


def test_slow_profile_admits_seven_second_query_but_does_not_change_thresholds():
    gate = YSettle(first_ready=True,profile=SLOW_Y_SPEC)
    yaw = reference_y_first_ready(ANCHOR,36.,{},profile=SLOW_Y_SPEC)[3]
    gate.update(ANCHOR,41.0,41*NS,None,True)
    gate.update(ANCHOR,41.0,41_250_000_000,(np.array([0.,0.,0.,0.,0.,yaw]),None,41_200_000_000),False)
    for i in range(9):
        elapsed = 41.2+i/10
        tick = 41_450_000_000+i*100_000_000
        _,events = gate.update(ANCHOR,elapsed,tick,(np.array([0.,0.,0.,0.,0.,yaw]),None,tick-60_000_000),False)
    event, = events
    assert event['approved'] and event['source_duration_ns']==800_000_000
    assert event['resume_source_ns']==41_250_000_000
    assert all(s['source_ns']>=event['resume_source_ns'] for s in event['samples'])
    start = event['sweep_start_active_s']
    outcomes = [reference_y_first_ready(ANCHOR,start+t,gate.started,profile=SLOW_Y_SPEC)[3]
                for t in (0.,3.,6.,9.)]
    np.testing.assert_allclose(outcomes,[yaw,yaw+radians(4.),yaw,yaw+radians(4.)],atol=1e-10)
