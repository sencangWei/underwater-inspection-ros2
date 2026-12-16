"""Replay the same T2 #07 packet stream before/after an isolated visual domain gate."""
import argparse
import json
import os
from pathlib import Path

import run_t2_window_replay as replay

SWITCH = "STAGE2_NATIVE_ACOUSTIC_RESPONSE_GATE"


def run(source, out, manifest, domain, gate):
    if out.exists() or out.with_name(out.name + "_failed").exists():
        raise ValueError("choose a fresh output path")
    info = json.loads(manifest.read_text())
    if info.get("only_replaced_ceres_archive_members") != ["Estimator.cpp.o"] or info.get(
            "diagnostic_environment_key") != SWITCH:
        raise ValueError("use the verified isolated visual-domain build")
    for name in list(os.environ):
        if name.startswith("STAGE2_"):
            del os.environ[name]
    os.environ.update(replay.SOURCE_PROFILE, ROS_DOMAIN_ID=str(domain),
                      FASTRTPS_DEFAULT_PROFILES_FILE=str(replay.ROOT / "stage1/config/fastdds.xml"))
    replay.PASS_ENV.update(STAGE2_VIO_FIXED_SEED="1", STAGE2_VIO_STARTUP_MODEL_GUARD="1",
                           STAGE2_VIO_STARTUP_PROBE_TRACE="1", **{SWITCH: "1" if gate else "0"})
    status = replay.replay(source, out, 24, solver_trace=True, reprojection_build=manifest)
    summary_path = out / "summary.json"
    replay_driver_summary = json.loads(summary_path.read_text())
    # The shared driver has a historically named binary override. Preserve its
    # original summary but label the measured intervention accurately.
    summary_path.rename(out / "raw-shared-driver-summary.json")
    replay_driver_summary.update(experiment_reprojection_consistency=False,
                                 experiment_native_acoustic_response=True,
                                 experiment_visual_domain_gate=gate,
                                 concurrency_note="isolated ROS domain, machine may have concurrent trials")
    summary_path.write_text(json.dumps(replay_driver_summary, indent=2) + "\n")
    if status:
        out.rename(out.with_name(out.name + "_failed"))
    return status


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("source", type=Path)
    p.add_argument("out", type=Path)
    p.add_argument("build_manifest", type=Path)
    p.add_argument("--domain", type=int, choices=(220, 221), default=220)
    p.add_argument("--visual-domain-gate", action="store_true")
    a = p.parse_args()
    raise SystemExit(run(a.source.resolve(), a.out.resolve(), a.build_manifest.resolve(),
                         a.domain, a.visual_domain_gate))
