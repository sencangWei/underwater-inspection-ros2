"""Score native OKVIS world/world pose CSVs in NED on shared source stamps, offline."""

import argparse
import csv
import json
from pathlib import Path
import sqlite3

import numpy as np
from scipy.spatial.transform import Rotation

from audit_t2_lateral_capture import aligned_planar_drift, read_topic, source_ns


# The tracked body stays FRD. Rotate only its parent, OKVIS Z-up, into a
# forward/right/down frame before first-sample yaw alignment to NED truth.
NED_FROM_NATIVE = Rotation.from_matrix(np.diag([1., -1., -1.]))


def native_pos_and_yaw_to_ned_like(position, quat_xyzw):
    p, q = np.asarray(position, dtype=float), np.asarray(quat_xyzw, dtype=float)
    if p.ndim != 2 or p.shape[1:] != (3,) or q.shape != (len(p), 4) or not len(p):
        raise ValueError("expected native position and FRD-in-world quaternion rows")
    if not np.isfinite(p).all() or not np.isfinite(q).all() or np.any(abs(np.linalg.norm(q, axis=1)-1) > 1e-3):
        raise ValueError("nonfinite pose or non-unit native quaternion")
    forward = (NED_FROM_NATIVE * Rotation.from_quat(q)).apply([1., 0., 0.])
    if np.any(np.linalg.norm(forward[:, :2], axis=1) < 1e-8):
        raise ValueError("native yaw undefined: vertical body forward")
    return NED_FROM_NATIVE.apply(p), np.arctan2(forward[:, 1], forward[:, 0])


def score(t, truth_position_xy, truth_yaw, ticks, native_position, native_quat, origin, last_attach_ns):
    xy, yaw = native_pos_and_yaw_to_ned_like(native_position, native_quat)
    drift = aligned_planar_drift(t, truth_position_xy, truth_yaw, ticks, xy[:, :2], yaw, origin)
    if len(drift) != len(ticks):
        raise ValueError("not all common native stamps have valid truth interpolation")
    delta = np.array([[r["estimate_n_m"]-r["actual_n_m"], r["estimate_e_m"]-r["actual_e_m"]] for r in drift])
    errs = np.linalg.norm(delta, axis=1)
    rms = lambda arr: float(np.sqrt(np.mean(np.square(arr))))
    before = ticks <= last_attach_ns
    after = ~before
    if not before.any() or not after.any():
        raise ValueError("last acoustic attachment does not split a measured task into two parts")
    tail = (delta[-1]-delta[before][-1])
    return {
        "common_samples": len(drift),
        "full_task_rms_m": rms(errs),
        "first_22s_rms_m": rms(errs[ticks <= origin + 22_000_000_000]),
        "through_last_attach_rms_m": rms(errs[before]),
        "after_last_attach_rms_m": rms(errs[after]),
        "final_error_m": float(errs[-1]),
        "first_over_half_m_s": next((r["task_s"] for r in drift if r["planar_error_m"]>.5), None),
        "last_attach_error_ne_m": delta[before][-1].tolist(),
        "endpoint_error_ne_m": delta[-1].tolist(),
        "incremental_tail_error_ne_m": tail.tolist(),
        "incremental_tail_error_m": float(np.linalg.norm(tail)),
        "median_yaw_error_deg": float(np.median([r["yaw_error_deg"] for r in drift])),
        "tail_samples": int(after.sum()),
    }


def main():
    from nav_msgs.msg import Odometry

    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("capture", type=Path)
    p.add_argument("replay", type=Path, nargs="+")
    p.add_argument("--native-world-world", action="store_true", required=True,
                   help="assert these CSVs are raw OKVIS pose output, not the local NED router")
    args = p.parse_args()
    case = args.capture.resolve()
    events = [json.loads(r) for r in (case/"pilot.jsonl").read_text().splitlines()]
    origin = next(e["source_ns"] for e in events if e["event"]=="task_started")
    end = next(e["source_ns"] for e in events if e["event"]=="task_finished")
    bag, = (case/"raw").glob("*.db3")
    with sqlite3.connect(bag.as_uri()+"?mode=ro", uri=True) as db:
        gt = read_topic(db, "/bluerov2/odometry", Odometry)
    if not gt or any(m.header.frame_id!="world_ned" for m in gt):
        raise ValueError("expected original NED truth only for offline scoring")
    t = np.array([source_ns(m.header.stamp) for m in gt], dtype=np.int64)
    if not np.all(np.diff(t)>0):
        raise ValueError("truth ticks must advance strictly")
    p_xy = np.array([[p.x,p.y] for p in (m.pose.pose.position for m in gt)])
    y = Rotation.from_quat([[q.x,q.y,q.z,q.w] for q in (m.pose.pose.orientation for m in gt)]).as_euler("xyz")[:,2]

    poses, last_ns = {}, {}
    for run in args.replay:
        cfg = json.loads((run/"command.json").read_text())
        meta = json.loads((run/"summary.json").read_text())
        player = cfg["player"]
        if (player[:3] != ["ros2","bag","play"] or Path(player[3]).resolve() != case/"raw"
                or ("capture" in cfg and Path(cfg["capture"]).resolve()!=case)
                or not meta["passed"] or meta["truth_or_actuation_replayed"]):
            raise ValueError(f"not a successful no-truth replay of the requested source: {run}")
        if meta["observed_frozen_packets"]!=meta["all_frozen_packets"]:
            raise ValueError(f"frozen acoustic packet delivery differs: {run}")
        last_ns[run.name] = max(x["frame_ns"] for x in meta["native_task_decisions"] if x["decision"]=="FACTOR")
        with (run/"odometry-pose.csv").open() as f:
            rows = [r for r in csv.DictReader(f) if origin<=int(r["source_ns"])<=end]
        lookup = {int(r["source_ns"]):r for r in rows}
        if len(lookup)!=len(rows) or run.name in poses:
            raise ValueError(f"repeated sample tick or ambiguous run name: {run}")
        poses[run.name] = lookup
    ticks = np.array(sorted(set.intersection(*(set(pose) for pose in poses.values()))), dtype=np.int64)
    if not len(ticks):
        raise ValueError("no common sensor stamps")
    out = {}
    for name, rows in poses.items():
        arr = np.array([[float(rows[i][k]) for k in ("x_m","y_m","z_m","qx","qy","qz","qw")] for i in ticks])
        out[name] = score(t,p_xy,y,ticks,arr[:,:3],arr[:,3:],origin,last_ns[name])
        out[name]["last_acoustic_attach_s"] = (last_ns[name]-origin)/1e9
    print(json.dumps({"basis":"native OKVIS Z-up FRD to NED-like via Rx(pi), then first matched yaw/position alignment",
                      "task_end_s":(end-origin)/1e9,"truth_use":"offline only",
                      "causal_arrival_validation":False,"runs":out}, indent=2, allow_nan=False))


if __name__=="__main__":
    main()
