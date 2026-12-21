# Paper-inspired diagnostics · 2026-12-21

See `docs/paper-inspired-tests-20261221.md` for methods and full tables.

Files:
- `current_response_summary.json`: ROVSYS-style B1 current response (0.30/0.50/0.70 m/s; default / yaw Kp=1 / translation Kp*1.5 / Kp*2.5).
- `B1_truth_hold_disturbance_403`, `_404_failed` ... `_409_failed`: raw pilot, feedback, bag, snapshots.
- `covariance_consistency.json`: SVIn2 covariance NEES on echo-sonar A/B runs.
- `tracking_continuity.json`: SVIn2 tracking continuity metrics on echo-sonar A/B runs.
- `dob_history_probe.json`: synthetic HorizontalDOB sign-reversal retain vs reset diagnostic.

These are diagnostics, not formal H3 or SVIn2 closed-loop acceptance.
