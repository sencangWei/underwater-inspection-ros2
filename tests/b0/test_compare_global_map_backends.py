import importlib.util
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
SCRIPT = ROOT / "experiments/replays/compare_global_map_backends.py"


def _load_module():
    spec = importlib.util.spec_from_file_location(
        "compare_global_map_backends", SCRIPT)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_aggregate_backend_reports_mean_and_std():
    module = _load_module()
    records = [
        {
            "raw": {"xy_rmse_m": 0.1, "xy_max_m": 0.2, "xy_end_m": 0.15,
                    "z_rmse_m": 0.01, "z_end_m": 0.01,
                    "yaw_rmse_deg": 1.0, "yaw_max_deg": 2.0, "yaw_end_deg": 0.5},
            "mapcorr": {"xy_rmse_m": 0.05, "xy_max_m": 0.1, "xy_end_m": 0.06,
                        "z_rmse_m": 0.01, "z_end_m": 0.01,
                        "yaw_rmse_deg": 0.5, "yaw_max_deg": 1.0, "yaw_end_deg": 0.2},
            "tracking_loss_count": 2,
            "tracking_recovery_count": 2,
            "task_duration_s": 100.0,
            "echo_pose_graph": {"keyframes": 10, "selected_closures": 3,
                                "rtab_links_sent": 2},
            "rtab_db": {"user_closure_pairs": 2},
        },
        {
            "raw": {"xy_rmse_m": 0.3, "xy_max_m": 0.4, "xy_end_m": 0.35,
                    "z_rmse_m": 0.03, "z_end_m": 0.02,
                    "yaw_rmse_deg": 3.0, "yaw_max_deg": 4.0, "yaw_end_deg": 1.0},
            "mapcorr": {"xy_rmse_m": 0.15, "xy_max_m": 0.2, "xy_end_m": 0.16,
                        "z_rmse_m": 0.01, "z_end_m": 0.01,
                        "yaw_rmse_deg": 1.5, "yaw_max_deg": 2.0, "yaw_end_deg": 0.4},
            "tracking_loss_count": 4,
            "tracking_recovery_count": 4,
            "task_duration_s": 110.0,
            "echo_pose_graph": {"keyframes": 12, "selected_closures": 5,
                                "rtab_links_sent": 4},
            "rtab_db": {"user_closure_pairs": 4},
        },
    ]
    summary = module.aggregate_backend(records)
    assert summary["run_count"] == 2
    assert summary["mapcorr.xy_rmse_m"]["n"] == 2
    assert summary["mapcorr.xy_rmse_m"]["mean"] == 0.1
    assert summary["echo.selected_closures"]["mean"] == 4.0
    assert summary["rtab.user_closure_pairs"]["mean"] == 3.0


def test_load_runs_merges_cli_and_manifest(tmp_path):
    module = _load_module()
    run = tmp_path / "visual_run"
    run.mkdir()
    manifest_path = tmp_path / "manifest.json"
    manifest_path.write_text(json.dumps({"backends": {
        "visual_rtab": ["visual_run"],
        "sonar_graph": [],
    }}))
    class Args:
        visual_run = [run.resolve()]
        sonar_run = []
        manifest = None
    runs = module.load_runs(Args())
    assert runs["visual_rtab"] == [run.resolve()]
    assert runs["sonar_graph"] == []

    class ManifestArgs:
        visual_run = []
        sonar_run = []
        manifest = manifest_path
    runs = module.load_runs(ManifestArgs())
    assert runs["visual_rtab"] == [run.resolve()]
    assert runs["sonar_graph"] == []
