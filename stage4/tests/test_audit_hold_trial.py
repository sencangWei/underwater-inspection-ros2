from dataclasses import replace
import json
from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import audit_hold_trial as audit
from audit_hold_smoke_truth import Odom


S = 1_000_000_000
MS = 1_000_000
RELEASE = 5*S
RETURN = 6*S
HOLD = 7*S


def inputs():
    def pose(t):
        x = .3*(t-RELEASE)/S if t <= RELEASE else .2 if t <= RETURN else .04
        vx = .3 if t <= RELEASE else .02
        return Odom(('world_ned', 'bluerov2/odometry'), (x, 0., 2.5), (0., 0., 0., 1.), (vx, 0., 0.))

    def sample(t, mode, **kw):
        return dict(event='hold_sample', feedback_source='truth', mode=mode, source_ns=t,
                    lock_stamp_ns=RELEASE, translation_permitted=True, **kw)

    truth = [(t, pose(t)) for t in range(2*S, HOLD+10*S+20*MS, 10*MS)]
    joys = [(t, (1., 0., 0., 0.)) for t in range(2*S, RELEASE, 20*MS)]
    joys.extend([(RELEASE, (0., 0., 0., 0.))])
    pilot = [dict(event='task_started', feedback_source='truth', source_ns=2*S),
             sample(RELEASE+20*MS, 'brake', reason='locked_on_release', reset_integrators=True),
             sample(RETURN, 'return')]
    pilot.extend(sample(t, 'hold') for t in range(HOLD, HOLD+10*S+20*MS, 20*MS))
    return pilot, truth, joys


def test_releases_against_truth_and_covers_two_seconds_in_band():
    result = audit.trial_motion(*inputs(), .3)
    physical = result['physical_truth']
    assert result['release_speed_in_band'] and result['lock_reset_logged']
    assert result['steady_window_diagnostic']['covered_and_in_nominal_band']
    assert result['steady_window_diagnostic']['recorded_truth_samples'] == 201
    assert result['timing_s']['brake_command_to_return'] == pytest.approx(.98)
    assert result['first_return_reference']['speed_mps'] == pytest.approx(.02)
    assert result['first_return_reference']['displacement_along_release_direction_m'] == pytest.approx(.2)
    assert result['complete_truth_hold_window']
    assert physical['final_hold_horizontal_error_m'] == pytest.approx(.04)


def test_one_truth_speed_excursion_is_not_explained_away_by_valid_release_speed():
    pilot, truth, joys = inputs()
    t, x = truth[217]
    truth[217] = t, replace(x, velocity=(.28, 0., 0.))
    result = audit.trial_motion(pilot, truth, joys, .3)
    assert result['release_speed_in_band']
    assert not result['steady_window_diagnostic']['covered_and_in_nominal_band']
    assert result['steady_window_diagnostic']['reason'] == 'truth_speed_outside_diagnostic_band'


def test_pre_release_gap_and_wrong_start_are_not_continuous_evidence():
    pilot, truth, joys = inputs()
    truth = [(t,x) for t,x in truth if not 4*S <= t <= 4*S+50*MS]
    window = audit.trial_motion(pilot, truth, joys, .3)['steady_window_diagnostic']
    assert not window['truth_cadence_ok'] and not window['covered_and_in_nominal_band']
    pilot[0]['source_ns'] = RELEASE-S
    window = audit.trial_motion(pilot, truth, joys, .3)['steady_window_diagnostic']
    assert not window['inside_task']


def test_incomplete_hold_is_reported_without_a_final_error():
    pilot, truth, joys = inputs()
    pilot.pop()
    pilot.append(dict(event='run_failed', feedback_source='truth', reason='stale'))
    result = audit.trial_motion(pilot, truth, joys, .3)
    assert result['run_failures'] == ['stale']
    assert not result['complete_truth_hold_window']
    assert result['physical_truth']['final_hold_horizontal_error_m'] is None


def test_steady_joy_must_remain_forward_and_fresh_for_entire_window():
    pilot, truth, joys = inputs()
    joys = [(t,ys) for t,ys in joys if not 3*S <= t < 3*S + 280*MS]
    result = audit.trial_motion(pilot, truth, joys, .3)
    assert not result['steady_window_diagnostic']['continuously_forward_joy']
    assert result['steady_window_diagnostic']['reason'] == 'invalid_or_nonforward_joy'


def test_wrong_feedback_or_case_cannot_be_counted(tmp_path, monkeypatch):
    pilot, truth, joys = inputs()
    summary = tmp_path/'summary.json'
    summary.write_text(json.dumps(dict(case='B0', feedback_source='truth', capture_complete=True,
                                      joystick_source='external')))
    monkeypatch.setattr(audit, 'read_jsonl', lambda path: pilot)
    monkeypatch.setattr(audit, 'bag_streams', lambda raw: {audit.TRUTH: truth, audit.JOY_TOPIC: joys})
    assert not audit.audit(tmp_path, 'BR2')['eligible_for_formal_count']
    with pytest.raises(ValueError, match='sealed B1 run'):
        audit.audit(tmp_path, 'H3')
    pilot[-1]['feedback_source'] = 'svin2'
    with pytest.raises(ValueError, match='explicit truth feedback'):
        audit.audit(tmp_path, 'BR2')
