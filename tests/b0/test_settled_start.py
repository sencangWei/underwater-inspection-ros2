from experiments.probes.svin2_depth.entry.settled_start import ShoreSamples, may_release


def test_imu_window_uses_source_time_and_drops_startup():
    w = ShoreSamples()
    for i in range(901):
        w.add((1_000_000_000 + i * 5_000_000, i))
    assert len(w.rows) == 501
    assert w.rows[0][1] == 400
    assert w.rows[-1][1] == 900
    assert not w.ready(5_499_999_999)
    assert w.ready(5_500_000_000)


def test_no_stitch_across_missing_samples():
    w = ShoreSamples()
    for i in range(901):
        if i != 540:
            w.add((i * 5_000_000, i))
    assert not w.ready(5_500_000_000)
    for i in range(901, 1042):
        w.add((i * 5_000_000, i))
    assert w.ready(5_500_000_000)
    assert w.rows[0][1] == 541


def test_release_needs_current_dry_confirmation_and_full_warmup(tmp_path):
    log = tmp_path / 'run.log'
    first = 100_000_000_000
    assert not may_release(log, first, first+10_000_000_000)
    for stamp, samples, warm, accepted in [
        (99, 510, 501, False), (108, 510, 0, False), (108, 498, 501, False),
        (111, 510, 501, False), (108, 510, 501, True),
    ]:
        log.write_text(f'[B0_ENTRY_DRY] frame_ns={stamp*10**9} samples={samples} warm={warm} bg=0 0 0\n')
        assert not may_release(log, first, first+9_999_999_999)
        assert may_release(log, first, first+10_000_000_000) == accepted
