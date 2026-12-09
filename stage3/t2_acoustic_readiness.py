"""Mechanical-fixture upper bound on CausalXY acoustic freshness, not estimator validity."""

from collections import Counter
from math import hypot

from t2_causal_xy import (
    MAX_ACOUSTIC_AGE, MAX_PACKET_AGE_NS, MAX_PAIR_DISPLACEMENT_M, MAX_PAIR_INTERVAL_NS,
    MIN_DISJOINT_UPDATES, NS,
)


def acoustic_readiness(fits, start, end):
    """Apply the observer's wire/readiness gates without adding attitude or truth."""
    if not start < end:
        raise ValueError("expected a positive task interval")
    last_support, accepted = 0, 0
    drops = Counter()
    spans = []
    for row in sorted(fits, key=lambda x: x['decision_clock_ns']):
        if row['status'] != 'accepted':
            continue
        receipt, ref, moving, lo, hi = (row[key] for key in ('decision_clock_ns', 'reference_ns',
                    'moving_ns', 'support_first_ns', 'support_last_ns'))
        if receipt > end:
            drops['after_task'] += 1
            continue
        if not (0 < lo <= ref < moving <= hi <= row['available_ns'] <= receipt and start <= ref):
            drops['not_task_causal'] += 1
            continue
        motion = row['T_reference_moving']
        if lo <= last_support:
            drops['shared_acoustic_support'] += 1
            continue
        if (moving-ref > MAX_PAIR_INTERVAL_NS or receipt-moving > MAX_PACKET_AGE_NS
                or hypot(motion['x_m'], motion['y_m']) > MAX_PAIR_DISPLACEMENT_M):
            drops['observer_packet_gate'] += 1
            continue
        accepted += 1
        last_support = hi
        expiry = min(end, moving+MAX_ACOUSTIC_AGE)
        if accepted < MIN_DISJOINT_UPDATES or receipt >= expiry:
            continue
        if spans and spans[-1][1] >= receipt:
            spans[-1] = spans[-1][0], max(expiry, spans[-1][1])
        else:
            spans.append((receipt, expiry))
    unsupported = [b[0]-a[1] for a,b in zip(spans,spans[1:])]
    duration = sum(b-a for a,b in spans)
    tail = end-spans[-1][1] if spans else end-start
    return dict(usable_packets=accepted, observer_wire_drops=dict(drops),
                fresh_fraction=duration/(end-start), fresh_duration_s=duration/NS,
                first_supported_s=(spans[0][0]-start)/NS if spans else None,
                longest_stale_after_ready_s=max([*unsupported,tail])/NS,
                end_stale_s=tail/NS, fresh_spans_task_s=[[(a-start)/NS,(b-start)/NS] for a,b in spans],
                scope="source-time acoustic upper bound; no attitude, compute/DDS latency, or control")
