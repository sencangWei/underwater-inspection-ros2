"""Synthetic sign-reversal probe for retaining vs resetting HorizontalDOB history.

This is a diagnostic of the geometry-constrained adaptation question on our
existing planar DOB, not a claim about real vehicle hydrodynamics.
"""

import argparse
import json
import math
from pathlib import Path

from horizontal_dob import AppliedThrustInterval, HorizontalDOB, HorizontalDOBConfig, HorizontalMotion


NS = 1_000_000_000
START = 2_000_000_000
DT = 0.1
# Sway values from the recorded BlueROV2 dynamics configuration.
MASS = 62.031
LINEAR = 11.30
QUAD = 44.25
CURRENT = 0.30
FLIP_S = 20.0
END_S = 35.0

CONFIG = HorizontalDOBConfig(
    (70.231, MASS), (1.65, LINEAR), (80.28, QUAD),
    filter_tau_s=.40, max_compensation_n=10., max_age_ns=250_000_000,
    min_interval_ns=10_000_000, max_interval_ns=150_000_000,
)


def drag(v):
    return (LINEAR + QUAD * abs(v)) * v


def simulate(reset_on_flip):
    dob = HorizontalDOB(CONFIG)
    t = 0.0
    v = 0.0  # held stationary; thrust cancels the current in this diagnostic
    previous_stamp = START
    dob.observe(START, HorizontalMotion(START, 'synthetic', (0., v), 0.))
    rows = []
    while t < END_S - 1e-9:
        old_t = t
        t = round(t + DT, 6)
        current = CURRENT if t < FLIP_S else -CURRENT
        if reset_on_flip and old_t < FLIP_S <= t:
            dob.reset()
        true_force = drag(current)
        applied_force = -true_force  # exact hold thrust; v remains zero
        stamp = START + round(t * NS)
        thrust = AppliedThrustInterval(previous_stamp, stamp, 'synthetic', (0., applied_force))
        obs = dob.observe(stamp, HorizontalMotion(stamp, 'synthetic', (0., v), 0.), thrust)
        error = obs.disturbance_ne_n[1] - true_force
        rows.append((t, current, v, obs.disturbance_ne_n[1], true_force, error, obs.status))
        previous_stamp = stamp
    return rows


def summarize(rows):
    after = [row for row in rows if row[0] >= FLIP_S]
    def window(seconds):
        w = [row for row in after if row[0] <= FLIP_S + seconds]
        return dict(
            mean_abs_error_n=round(sum(abs(r[5]) for r in w) / len(w), 4),
            max_abs_error_n=round(max(abs(r[5]) for r in w), 4),
            final_error_n=round(w[-1][5], 4),
        )
    return dict(first_2s=window(2.), first_5s=window(5.), tail_5s=window(END_S-FLIP_S))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out', type=Path)
    args = parser.parse_args()
    row_continue = simulate(False)
    row_reset = simulate(True)
    result = dict(
        scenario=dict(current_mps=CURRENT, flip_at_s=FLIP_S, steady_force_n=round(drag(CURRENT), 3),
                      filter_tau_s=CONFIG.filter_tau_s),
        continue_history=summarize(row_continue),
        reset_history=summarize(row_reset),
        samples=[
            dict(t=round(c[0], 2), true_force_n=round(c[4], 3),
                 continue_estimate_n=round(c[3], 3), reset_estimate_n=round(r[3], 3),
                 continue_error_n=round(c[5], 3), reset_error_n=round(r[5], 3))
            for c, r in zip(row_continue[::10], row_reset[::10])
            if FLIP_S - 2 <= c[0] <= FLIP_S + 8
        ],
        note='Synthetic 1D sway sign reversal on the existing HorizontalDOB; not field validation.',
    )
    text = json.dumps(result, indent=2, allow_nan=False) + '\n'
    if args.out:
        args.out.write_text(text)
    print(text, end='')


if __name__ == '__main__':
    main()
