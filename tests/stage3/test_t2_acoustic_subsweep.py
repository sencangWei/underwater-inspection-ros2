from pathlib import Path
import sys
from types import SimpleNamespace

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "stage3"))
from score_t2_sector_capture import replay_phase
from t2_acoustic_subsweep import contiguous_capture_pair, measured_prefix_events, stale_recovery_due


def beam_rows(bins, at=0):
    return [dict(stamp_ns=at+i, bearing_bin=b) for i,b in enumerate(bins)]


def test_measured_reverse_fragment_preserves_exact_rows_and_subset():
    previous = beam_rows(range(7), at=100)
    moving = beam_rows(range(6,1,-1), at=106)
    bounds, (first, second) = contiguous_capture_pair(previous, moving, 100, 5)
    assert bounds == (2,6)
    assert first == previous[2:]
    assert second == moving


def test_prior_support_and_frozen_width_cannot_be_reused():
    previous = beam_rows(range(7), at=100)
    moving = beam_rows(range(6,-1,-1), at=106)
    assert contiguous_capture_pair(previous, moving, 102, 5) is None
    assert contiguous_capture_pair(previous, moving, 103, 3) is not None


def test_missing_ray_cannot_be_recreated_or_reordered():
    previous = beam_rows([0,1,2,3,4,5], at=100)
    assert contiguous_capture_pair(previous, beam_rows([5,4,2,1], at=105), 0, 4) is None
    assert contiguous_capture_pair(previous, beam_rows([4,5,3,2], at=105), 0, 4) is None
    assert contiguous_capture_pair(previous, beam_rows([5,4,3,2], at=104), 0, 4) is None


def test_prefix_events_use_only_seen_rays_and_do_not_duplicate_full_leg():
    previous = beam_rows(range(12), at=100)
    moving = beam_rows(range(11,-1,-1), at=111)
    events = list(measured_prefix_events(previous,moving,4,118,122))
    assert len(events) == 1
    tick,kind,(_,rows,_) = events[0]
    assert tick == rows[-1]['stamp_ns'] == 118
    assert kind == 'partial'
    assert rows == moving[:8]


def test_recovery_requires_expired_source_support_not_delayed_arrival():
    age = 3_500_000_000
    moving = 12_000_000_000
    accepted = [dict(moving_ns=moving, decision_clock_ns=moving+800_000_000)]
    assert not stale_recovery_due([], moving+age+1, age)
    assert not stale_recovery_due(accepted, moving+age, age)
    assert stale_recovery_due(accepted, moving+age+1, age)
    accepted.append(dict(moving_ns=moving+age, decision_clock_ns=moving+age+1))
    assert not stale_recovery_due(accepted, moving+age+2, age)


def test_task_only_scoring_does_not_spend_rejected_startup_support():
    class Inputs:
        def __init__(self, report, *, sector, beam_parser):
            self.last_emitted_support_ns = 0

        def add_clock(self, tick):
            self.job = tick

        def next_job(self):
            if self.job is None:
                return None
            job, self.job = (self.job, self.last_emitted_support_ns), None
            return job

    def evaluate(job, *_args, **_options):
        tick, consumed = job
        return dict(reference_ns=tick-3, moving_ns=tick-1, support_last_ns=tick,
                    status='accepted' if not consumed else 'rejected')

    old = SimpleNamespace(IMU='imu', PRESSURE='pressure', SONAR='sonar')
    args = ([], [], [], [10, 13], (1, 5), 8, 15, None, None, (Inputs, evaluate, old))
    _, legacy = replay_phase(*args)
    trace, eligible = replay_phase(*args, task_only_support=True)
    assert legacy[0]['status'] == 'rejected'
    assert trace[0]['reason'] == 'outside_task_anchor_window'
    assert eligible[0]['status'] == 'accepted'
