from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "stage3"))
from t2_acoustic_residual_shadow import NS, audit, task_window


def native(ref, *, error=.24, sigma=.08, kind='POST'):
    ref = int(ref*NS)
    fields = (f'reference_ns={ref} moving_ns={ref+NS} available_ns={ref+2*NS} '
              f'frame_ns={ref+3*NS} source_first_ns={ref-NS} source_last_ns={ref+NS} '
              f'dx_m=0 dy_m=0 sigma_m={sigma}')
    marker = '[STAGE2_RELATIVE_XY_{}]'
    if kind in ('REJECT', 'PROBE'):
        return [f'{marker.format(kind)} {fields}']
    factor = f'{marker.format("FACTOR")} {fields}'
    return [factor, f'{marker.format(kind)} {fields} predicted_x_m={error} predicted_y_m=0']


def test_warning_occurs_on_attachment_frame_not_backdated_to_moving_stamp():
    result = audit(native(4) + native(9) + native(14, error=0), 2*NS, 30*NS)
    assert result['status'] == 'warning_detected'
    assert result['observations'] == 3
    warning = result['first_warning']
    assert warning['normalized_error'] == pytest.approx(3)
    assert warning['frame_ns'] == 12*NS
    assert warning['task_s'] == 10
    assert result['unobserved_suffix_s'] == 13


def test_excludes_warmup_crossing_support_and_post_task_attachment():
    result = audit(native(3) + native(5) + native(9), int(4.5*NS), 11*NS)
    assert result['status'] == 'unknown'
    assert result['excluded_records'] == 3
    assert result['first_warning'] is None


def test_gate_is_strictly_greater_than_two_sigma():
    result = audit(native(5) + native(10, error=.16) + native(15), 2*NS, 30*NS)
    assert result['status'] == 'no_warning_observed'
    assert result['first_warning'] is None


@pytest.mark.parametrize('missing', [
    native(10, kind='REJECT'), native(10, kind='PROBE'),
    native(10, kind='POST_INVALID'), native(10)[:1],
])
def test_missing_fit_breaks_streak_and_gives_no_recovery_evidence(missing):
    result = audit(native(5) + missing + native(15), 2*NS, 30*NS)
    assert result['observations'] == 2
    assert result['records'][1]['observation'] == 'unknown'
    assert result['first_warning'] is None


def test_only_probes_or_no_records_are_unknown():
    for lines in ([], native(5, kind='PROBE')):
        result = audit(lines, 2*NS, 30*NS)
        assert result['status'] == 'unknown'
        assert result['last_observed_frame_ns'] is None


@pytest.mark.parametrize('invalid,match', [
    (native(5) + native(5), 'duplicate'),
    (native(5) + native(5)[-1:], 'duplicate'),
    (native(5)[-1:], 'without earlier factor'),
    (native(5)[:1] + [native(5)[1].replace(f'frame_ns={8*NS}', f'frame_ns={9*NS}')], 'differ'),
    ([native(5)[0].replace(f'frame_ns={8*NS}', f'frame_ns={6*NS}')], 'noncausal'),
    ([native(5)[0].replace(f'source_last_ns={6*NS}', f'source_last_ns={9*NS}')], 'noncausal'),
    (native(5, sigma=0), 'invalid acoustic measurement'),
    (native(5, error=float('inf')), 'invalid acoustic posterior'),
    (native(10) + native(5), 'out of order'),
])
def test_corrupt_logs_fail_closed(invalid, match):
    with pytest.raises(ValueError, match=match):
        audit(invalid, 2*NS, 30*NS)


def test_capture_window_stops_at_task_finished_not_recording_tail():
    assert task_window([
        '{"event":"run_started","source_ns":1}',
        '{"event":"task_started","source_ns":2}',
        '{"event":"task_finished","source_ns":30}',
        '{"event":"run_failed","source_ns":35}',
    ]) == (2, 30)
