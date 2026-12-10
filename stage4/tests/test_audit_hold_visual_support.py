import json
from pathlib import Path
import subprocess
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import audit_hold_visual_support as audit


BASE = 4_899_487_418_000
STEP = 130_000_000


def trace(phase, stamp, matched=(12, 14), frame_id=9):
    return (f'I1210 10:15:10.512588 88834 ThreadedKFVio.cpp:135] {audit.TRACE}'
            f'phase={phase} frame_ns={stamp} frame_id={frame_id} qx=0.1 qy=0.9 '
            f'kp_left=35 kp_right=36 matched_left={matched[0]} matched_right={matched[1]}\n')


def pilot(run, *rows):
    (run / 'pilot.jsonl').write_text(''.join(json.dumps(row) + '\n' for row in rows))


def test_deduplicates_and_reports_per_eye_quantiles_and_coverage(tmp_path):
    first = trace('optimized', BASE, (4, 8))
    (tmp_path / 'run.log').write_text(
        'ignore\n' + first + first + trace('propagated', BASE, (0, 0))
        + trace('optimized', BASE + STEP, (14, 28))
        + trace('associated', BASE + STEP * 2, (5, 0))
        + f'W1 native {audit.MISSING}phase=optimized frame_ns={BASE + STEP * 2} frame_id=10\n')
    result = audit.audit(tmp_path, include_frames=True)
    optimized = result['phases']['optimized']
    assert result['status'] == 'optimized_observed'
    assert result['source_stamps_with_native_trace'] == 3
    assert result['log_counts'] == dict(marker_lines=6, invalid_marker_lines=0, duplicate_observation_lines=1)
    assert optimized['fraction_of_native_trace_stamps'] == pytest.approx(2 / 3)
    assert optimized['missing_state_marker_stamps'] == 1
    assert optimized['matched_left'] == dict(n=2, min=4, p10=5, median=9, p95=13.5, max=14)
    assert optimized['matched_right']['median'] == 18
    assert optimized['either_eye_below_floor'] == 1
    assert result['phases']['propagated']['either_eye_zero'] == 1
    assert 'verified geometric inliers' in result['interpretation']
    assert result['frames'][0]['optimized']['kp_right'] == 36
    assert 'optimized' not in result['frames'][2]


def test_invalid_and_conflicting_observations_are_not_evidence(tmp_path):
    (tmp_path / 'run.log').write_text(trace('optimized', BASE) + trace('optimized', BASE, frame_id=10)
                                      + trace('optimized', BASE + STEP, (40, 10)))
    result = audit.audit(tmp_path)
    assert result['status'] == 'no_valid_optimized_in_window'
    assert result['log_counts']['invalid_marker_lines'] == 1
    assert result['phases']['optimized']['conflicting_unique_stamps'] == 1
    assert result['phases']['optimized']['matched_left'] == {'n': 0}


def test_task_window_and_exact_controller_join_use_distinct_clocks(tmp_path):
    (tmp_path / 'run.log').write_text(trace('optimized', BASE) + trace('optimized', BASE + STEP))
    pilot(tmp_path, dict(event='task_started', source_ns=BASE + 10),
          dict(event='hold_sample', source_ns=BASE + 11, pose_stamp_ns=BASE, feedback_source='svin2'),
          dict(event='hold_sample', source_ns=BASE + 21, pose_stamp_ns=BASE, feedback_source='svin2'),
          dict(event='hold_sample', source_ns=BASE + 24, pose_stamp_ns=BASE + 1, feedback_source='svin2'),
          dict(event='hold_sample', source_ns=BASE + 31, pose_stamp_ns=BASE, feedback_source='truth'),
          dict(event='hold_sample', source_ns=BASE + STEP + 20, pose_stamp_ns=BASE + STEP, feedback_source='svin2'),
          dict(event='task_finished', source_ns=BASE + STEP + 21),
          dict(event='hold_sample', source_ns=BASE + STEP + 22, pose_stamp_ns=BASE + STEP, feedback_source='svin2'))
    result = audit.audit(tmp_path, 'task')
    assert result['phases']['optimized']['valid_unique_stamps'] == 1
    controller = result['controller']
    assert controller['hold_sample_ticks'] == 5
    assert controller['unique_svin2_pose_stamps'] == 3
    assert controller['exact_optimized_unique_pose_stamps'] == 2
    assert controller['exact_optimized_poses_outside_window'] == 1
    assert controller['exact_optimized_ticks'] == 3
    assert controller['unmatched_svin2_pose_stamps'] == [BASE + 1]


def test_cli_reports_disabled_trace_and_refuses_overwrite(tmp_path):
    (tmp_path / 'run.log').write_text('no native trace here\n')
    out = tmp_path / 'result.json'
    command = [sys.executable, audit.__file__, str(tmp_path), '--out', str(out)]
    assert subprocess.run(command, capture_output=True).returncode == 0
    original = out.read_bytes()
    assert json.loads(original)['status'] == 'native_trace_not_observed'
    assert json.loads(original)['phases']['optimized']['fraction_of_native_trace_stamps'] is None
    assert subprocess.run(command, capture_output=True).returncode == 2
    assert out.read_bytes() == original
