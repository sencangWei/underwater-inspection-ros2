from b0_feedback_watch import FeedbackWatch, LIMIT_NS


def watch():
    events = []
    monitor = FeedbackWatch(lambda name, **data: events.append((name, data)))
    return monitor, events


def test_monotonic_deadline_with_frozen_clock_and_duplicate_pose():
    m, events = watch()
    m.tick(9 * LIMIT_NS)
    assert not events
    m.clock = 500
    start = 10 * LIMIT_NS
    m.pose(500, start)
    m.pose(500, start + 220_000_000)
    m.pose(490, start + LIMIT_NS)
    m.tick(start + LIMIT_NS + 1)
    m.tick(start + LIMIT_NS + 30_000_000)
    assert [k for k, _ in events] == ['armed', 'timeout']
    assert events[-1][1]['silence_ns'] == LIMIT_NS + 1
    assert events[-1][1]['reason'] == 'silence'
    m.pose(500, start + LIMIT_NS + 40_000_000)
    assert len(events) == 2
    m.pose(600, start + LIMIT_NS + 50_000_000)
    assert events[-1][0] == 'recovered'


def test_source_age_late_packet_cannot_clear_alarm():
    m, events = watch()
    m.clock = 1_000_000_000
    m.pose(m.clock, 0)
    m.clock += 300_000_000
    m.tick(5_000_000)
    m.pose(1_010_000_000, 10_000_000)
    assert events[-1][1]['reason'] == 'source_age'
    m.pose(m.clock, 15_000_000)
    assert [k for k, _ in events] == ['armed', 'timeout', 'recovered']


def test_late_poll_records_gap_before_accepting_next_pose():
    m, events = watch()
    m.pose(1, 0)
    m.pose(370_000_001, 370_000_000)
    assert [k for k, _ in events] == ['armed', 'timeout', 'recovered']
    assert events[1][1]['silence_ns'] == 370_000_000
    assert m.max_gap == 370_000_000


def test_bursts_and_slow_clock_do_not_reset_new_pose_timer():
    m, events = watch()
    for i in range(1, 1200):
        m.pose(i, i * 5_000_000)
    assert [k for k, _ in events] == ['armed']
    assert m.max_gap == 5_000_000
    assert LIMIT_NS == 250_000_000
