import json
import sqlite3
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "stage3"))
from score_clear_water_runs import evaluate, summarize_run


def _make_run(root: Path, name: str, *, completed=True, fallback=0,
              pause_ms=280.0, round_trip=True, type4_rows=4):
    run = root / name
    run.mkdir(parents=True)
    (run / "summary.json").write_text(json.dumps({
        "completed": completed,
        "process_exit": {"stonefish": 0},
    }))
    events = [
        {"event": "task_started", "source_ns": 1},
    ]
    goals = 2 if round_trip else 1
    for i in range(goals):
        events.append({"event": "goal_arrival_latched",
                       "source_ns": 10 + i,
                       "position": [7.0, -0.2] if i == 0 else [0.0, 0.0]})
    events.extend([
        {"event": "tracking_loss", "source_ns": 20,
         "cause": "status_invalid:stale_source_stamp"},
        {"event": "tracking_resumed", "source_ns": 21,
         "pause_ns": int(pause_ms * 1e6)},
        {"event": "task_finished", "source_ns": 30},
    ])
    (run / "pilot.jsonl").write_text(
        "".join(json.dumps(r) + "\n" for r in events))
    nav2 = [{"event": "nav2_replan_ok"}]
    for _ in range(fallback):
        nav2.append({"event": "nav2_base_fallback", "reason": "planning_failures"})
    (run / "nav2_replan.jsonl").write_text(
        "".join(json.dumps(r) + "\n" for r in nav2))
    (run / "echo_pose_graph_summary.json").write_text(json.dumps({
        "keyframes": 500, "selected_closures": 300,
        "rtab_links_queued": 40, "rtab_links_sent": 30,
        "rtab_links_not_in_wm": 5, "rtab_links_failed": 0,
    }))
    con = sqlite3.connect(run / "rtabmap.db")
    con.execute("create table Node(id integer primary key)")
    con.execute("create table Link(from_id integer, to_id integer, type integer)")
    for i in range(type4_rows // 2):
        con.execute("insert into Link values (?,?,4)", (10 + i, 1 + i))
        con.execute("insert into Link values (?,?,4)", (1 + i, 10 + i))
    con.execute("insert into Node values (1)")
    con.commit()
    con.close()
    return run


def test_summarize_and_evaluate_round_trip(tmp_path):
    run = summarize_run(_make_run(tmp_path, "blind_roundtrip_pass"))
    assert run["round_trip"] is True
    assert len(run["goal_latches"]) == 2
    assert run["fallback_count"] == 0
    assert run["rtab_type4_pairs"] == 2
    assert evaluate(run) == []


def test_evaluate_rejects_fallback_and_long_loss(tmp_path):
    run = summarize_run(_make_run(tmp_path, "blind_roundtrip_bad",
                                  fallback=1, pause_ms=2500.0))
    reasons = evaluate(run)
    assert any(r.startswith("fallback=") for r in reasons)
    assert any(r.startswith("loss_pause_ms=") for r in reasons)
