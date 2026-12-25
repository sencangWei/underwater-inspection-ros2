from pathlib import Path
import sys
from types import SimpleNamespace

import numpy as np
import pytest

sys.path.insert(0,str(Path(__file__).resolve().parents[2] / "stage3"))
from bay_approach_brake import (NOMINAL_DECEL_MPS2, RESPONSE_BUDGET_S, approach_speed,
                               attach_approach_brake, bounded_forward_wrench)
from pipe_functional_bay import BAY_SECONDS


def test_speed_cap_reserves_measured_braking_distance_and_delay():
    assert approach_speed(-.03) == approach_speed(0.) == 0.
    assert approach_speed(.02)<approach_speed(.2)
    cap = approach_speed(.2)
    assert cap*RESPONSE_BUDGET_S+cap**2/(2*NOMINAL_DECEL_MPS2) == pytest.approx(.2)


def test_brakes_before_target_in_correct_body_direction_without_changing_lateral_or_heave():
    tau = np.array([4., -3., 9., 0., 0., 2.])
    anchor = np.array([0.,0.,2.5,0.])
    pose = [0.58,0.,3.2,0.,0.,np.pi/2]
    outcome = bounded_forward_wrench(tau, anchor, pose, [0.,-.16], 40., 55.)
    assert outcome['remaining_m'] > 0.
    assert outcome['forward_nominal_n'] > 0. > outcome['forward_applied_n']
    assert tau[0] == pytest.approx(4.)
    np.testing.assert_allclose(tau[2:], [9.,0.,0.,2.])


def test_does_not_override_existing_stronger_braking():
    tau = np.array([-11., 1., 3., 0., 0., 0.])
    bounded_forward_wrench(tau,[0.,0.,2.5,0.],[.69,0.,3.2,0.,0.,0.],[.16,0.],40.,55.)
    np.testing.assert_array_equal(tau,[-11.,1.,3.,0.,0.,0.])


def test_only_approach_shaping_clears_longitudinal_integral_and_records():
    ctl = SimpleNamespace(integral=np.array([3.,2.,0.,0.]),Kd=np.diag([40.,40.,50.,1.5]),max_force=55.)
    def nominal(*_):
        ctl.integral[:2] += (.5,.1)
        return np.array([5.,1.,9.,0.,0.,2.]),{}
    ctl.compute_control = nominal
    rows = []
    pilot = SimpleNamespace(position=ctl,started=1,finished=None,paused_ns=0,anchor=[0.,0.,2.5,0.],
                            tick=int(BAY_SECONDS*1e9),report=lambda event,**d: rows.append((event,d)))
    attach_approach_brake(pilot)
    args = (None,[.58,0.,3.2,0.,0.,0.],[.16,0.],.02)
    assert ctl.compute_control(*args)[0][0] == 5.
    assert ctl.integral[0] == 3.5
    assert not rows
    pilot.tick += 1
    assert ctl.compute_control(*args)[0][0] < 0.
    assert ctl.integral[0] == 0.
    assert ctl.integral[1] == pytest.approx(2.2)
    assert rows[0][0] == 'survey_approach_brake'
    pilot.finished = pilot.tick
    pilot.tick += 300_000_000
    assert ctl.compute_control(*args)[0][0] == 5.
    assert ctl.integral[0] == .5
    assert len(rows) == 1
