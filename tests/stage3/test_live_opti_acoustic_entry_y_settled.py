from math import radians
from pathlib import Path
import sys

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "stage3"))
from live_opti_acoustic_entry_corner_transfer import (SETTLED_PASSES, SETTLED_TASK_SECONDS, Y_DWELLS,
    YSettle, reference_y_repeat, reference_y_settled, settled_route_age, within_corridor)
from live_opti_acoustic_survey_reference import survey_pilot_source


ANCHOR = np.array([-5.15, 0., 2.5, 0.])
NS = 1_000_000_000


def sample(age, yaw):
    return np.array([0.,0.,0.,0.,0.,yaw]), None, int(age*NS)


def test_only_two_bounded_holds_are_inserted_into_existing_reference():
    assert SETTLED_TASK_SECONDS == 57.
    assert Y_DWELLS == {'y_reference': (9.,13.),'y_query': (31.,35.)}
    assert SETTLED_PASSES == {
        'x_reference':(1.,7.), 'y_reference':(13.,17.), 'x_transfer':(19.,24.),
        'x_station':(24.,29.), 'y_query':(35.,39.)}
    for t in np.linspace(0.,57.,115):
        pose = reference_y_settled(ANCHOR,t)
        np.testing.assert_array_equal(pose,reference_y_repeat(ANCHOR,settled_route_age(t)))
        assert within_corridor(ANCHOR,pose)


def test_gate_approves_only_distinct_fresh_admitted_samples_before_start():
    gate = YSettle()
    yaw = reference_y_settled(ANCHOR,9.)[3]
    for tick in range(121,130):
        t = tick/10
        target, events = gate.update(ANCHOR,t,int(t*NS),sample(t,yaw),False)
        assert events == []
        assert target[3] == yaw
    _, (proof,) = gate.update(ANCHOR,13.,13*NS,sample(12.9,yaw),False)
    assert proof['approved']
    assert proof['source_duration_ns'] == 800_000_000
    assert len(proof['samples']) == 9
    target, events = gate.update(ANCHOR,14.,14*NS,sample(14.,yaw),False)
    assert target[3]>yaw
    assert events==[]


def test_stale_and_bad_yaw_do_not_release_the_scan_and_return_is_continuous():
    gate = YSettle()
    yaw = reference_y_settled(ANCHOR,9.)[3]
    for tick in range(121,130):
        t = tick/10
        wrong = radians(1.5) if tick==125 else 0.
        gate.update(ANCHOR,t,int(t*NS),sample(t,yaw+wrong),False)
    _, (proof,) = gate.update(ANCHOR,13.,13*NS,sample(12.7,yaw),False)
    assert not proof['approved']
    for t in (13.,14.,16.9,17.):
        target, events = gate.update(ANCHOR,t,int(t*NS),sample(t,yaw),False)
        assert target[3]==yaw
        assert events==[]
    after,_ = gate.update(ANCHOR,17.+1e-5,17*NS+10_000,sample(17.,yaw),False)
    assert abs(after[3]-yaw)<1e-8


def test_pause_and_motion_break_continuity_without_reusing_samples():
    for perturbation in ('pause','rotate','repeat'):
        gate = YSettle()
        yaw = reference_y_settled(ANCHOR,31.)[3]
        first_time = 34.1
        for tick in range(341,350):
            t = tick/10
            stamp = first_time if perturbation=='repeat' else t
            offset = radians(.2) if perturbation=='rotate' and tick==345 else 0.
            gate.update(ANCHOR,t,int(t*NS),sample(stamp,yaw+offset),
                        perturbation=='pause' and tick==345)
        _, proofs = gate.update(ANCHOR,35.,35*NS,sample(34.9,yaw),False)
        assert len(proofs)==1 and not proofs[0]['approved']


def test_only_opt_in_switches_the_unchanged_guarded_pilot_target_call():
    path = Path(__file__).resolve().parents[2] / 'evidence/phase2/stage2-acceptance-20261208/pilot.py'
    original = path.read_text()
    ordinary = survey_pilot_source(original,205)
    isolated = survey_pilot_source(original,205,settle_y=True)
    assert ordinary != original and ordinary.replace('205*NS','45*NS')==original
    assert isolated.replace('target=self.settled_reference(self.anchor,elapsed,sample)',
                            'target=reference(self.anchor,elapsed)')==ordinary
    compile(isolated,str(path),'exec')
