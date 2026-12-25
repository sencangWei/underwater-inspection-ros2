# B0 paced actual-pose route-to-actuator evidence · 2026-12-10

Run #93 used 720p sensor acquisition at 0.60× and SVIn2-selected feedback with the untouched 0.55 m map certificate. The three actual-start queries at 60.23, 63.23 and 66.23 source seconds returned STOP because their start cells were uncertified. All four frozen-start queries found 3D paths. No guidance was recorded after the 67.01 s handoff, and no tracking command was accepted.

A bounded extraction from the stopped original bag followed by local decoding of six native snapshots put the 67.09 s exact routed pose `(0.527, -0.130, 3.264) m` outside that map's certified cells. The same snapshot certified the 67.29 s routed pose `(0.534, -0.132, 3.263) m`. The routed state subsequently drifted toward the surface with depth effort zero, reaching 3.099 m depth at 70.09 s and leaving certified cells. Reusing the same logged XY positions and testing a hypothetical constant 3.264 m depth put them in certified cells on the 70.09–71.69 s maps at all sampled 70.09–72.09 s pose times. This is a static A/B of map coverage, not a successful physical trajectory. It grounds the independent Bar30 handoff-depth hold and the bounded same-map retry after measured travel.

The unsuccessful run is also recorder-confounded. The recorder stopped with SQLite `database is locked` and exit `-6`, leaving no sealed metadata. A bounded read-only SQLite inspection while the writer was active could have contributed to contention. The observed clock-stale pilot shutdown cannot independently confirm a simulation clock fault. Do not inspect a SQLite file during recording. No raw payloads or originals were moved here.

[Run summary](B0_svin2_cross_pipe_survey_93_failed/summary.json) · [Pilot source-clock log](B0_svin2_cross_pipe_survey_93_failed/pilot.jsonl) · [Actual-start queries](B0_svin2_cross_pipe_survey_93_failed/live_3d_actual_start.jsonl) · [Fixed-start queries](B0_svin2_cross_pipe_survey_93_failed/live_3d_queries.jsonl) · [Full process log](B0_svin2_cross_pipe_survey_93_failed/run.log)

## Depth-retention repeats, no authorized XY

| B0 Cloud run, SVIn2 feedback | Post-survey source budget | Bar30 start latch | Measured Bar30 range, 300 samples | Guidance / nonzero-XY wrenches | Result |
| --- | ---: | ---: | ---: | ---: | --- |
| #92 normal recording | 30.0 s | 3.24992 m | 3.20019–3.25220 m | 0 / 0 of 2,497 | Sealed, tracker timeout |
| #91 bounded same-map retry and light recording | 30.0 s | 3.24874 m | 3.19909–3.25249 m | 0 / 0 of 2,498 | Sealed, tracker timeout |

The physical horizontal coast from the original truth logs was 0.165 m and 0.171 m respectively, not plan actuation. Truth was used after recording for evaluation only. The light bag omitted two raw stereo payload topics while continuing live acquisition, visualization and mapping. Commanded wrench and measured actuator forces are separate signals. [#92 bag audit](92-verified-actuation.json) · [#91 bag audit](91-verified-actuation.json) · [#91 recording scope](B0_svin2_cross_pipe_survey_91_failed/config_snapshot/tracking_recording_scope.json)

Early #91 actual-start read-only queries were STOP with start uncertified and goal certified, while four fixed-start 3D queries returned paths. A local offline recheck of three later original native map payloads paired TF and poses with the recorded Stage 2 status and reapplied the unchanged `live_request` and `query` functions:

| Original map at source time | First tested certified exact pose time | Planned length |
| --- | --- | ---: |
| +67.29 s | +68.29 s | 2.322 m |
| +68.79 s | +68.79 s | 2.314 m |
| +72.29 s | +72.29 s | 2.320 m |

Each snapshot had twelve exact candidate requests in the checked window; all three paths satisfied the original certificate. Decode and plan took approximately 1.4 s wall locally, not the runtime of the original cloud worker. Offline evaluation shows that late geometry was available, **not** that computation completed while the cloud map/pose remained eligible. The original worker did not record a per-attempt reject/finish reason; next instrumentation should expose cache identity, job finish lag versus newer native maps, and lease emission admission distinctly. Do not call the three runs online route execution.

The original runs remain at `/root/autodl-tmp/stage4/evidence-stage3/`; only evidence summaries, event logs and small configuration snapshots are copied here. The [audit reader](../../../experiments/audits/audit_online_bay_run.py) requires a stopped, sealed recorder before reading the database.
