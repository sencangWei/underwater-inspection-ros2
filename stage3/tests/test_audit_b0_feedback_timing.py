import sys
from pathlib import Path

import pytest

pytest.importorskip('rtabmap_msgs.msg')
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from audit_b0_feedback_timing import camera_trace, delays, stale_episodes


def test_stale_episode_records_router_recovery_without_counting_every_poll():
    ms = 10**6
    events = [
        dict(reason='stale_source_stamp', source_clock_ns=t * ms, source_ns=100 * ms)
        for t in (360, 380)
    ]
    events.append(dict(reason='ok', source_clock_ns=400 * ms, source_ns=220 * ms,
                       odometry_published=True))
    assert stale_episodes(events, 359 * ms, 420 * ms) == [{
        'start_source_ns': 360 * ms, 'old_sample_ns': 100 * ms, 'first_age_ms': 260,
        'stale_checks': 2, 'replaced_by_sample_ns': 220 * ms, 'replacement_age_ms': 180,
        'stale_to_replacement_ms': 40,
    }]
    assert 'replaced_by_sample_ns' not in stale_episodes(events, 359 * ms, 399 * ms)[0]


def test_trace_and_delays_match_exact_stamp_at_epoch_scale():
    wall, duration = camera_trace([
        'STAGE1_GRAPHICS statistic',
        '[INFO] [1796785336.532711502] [node]: STAGE1_STEREO snapshot=179 stamp_ns=42 publish_us=592',
    ])
    assert wall == {42: 1796785336532711502}
    assert duration == {42: 592}
    assert delays(wall, {42: wall[42] - 2001, 43: 0})['median_ms'] == pytest.approx(.002001)
