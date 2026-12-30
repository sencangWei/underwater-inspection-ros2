"""Bringup profile loading and estimator path resolution (configs/bringup/*.yaml)."""

import shutil

import pytest

from b0.bringup import BRINGUP_DIR, bringup_names, load_bringup


def test_bringup_profiles_listed():
    assert set(bringup_names()) == {"sim_b0", "real_b0"}


def test_sim_bringup_defaults():
    cfg = load_bringup("sim_b0")
    assert cfg.name == "sim_b0"
    assert cfg.mode == "simulation"
    assert cfg.source == "stonefish"
    assert cfg.runnable
    assert cfg.default_sonar_profile == "echo_omniscan3d"
    assert cfg.estimators["svini2_sonar_factors"].as_posix().endswith(
        ".local/releases/svin2-img1230/okvis_node")
    assert cfg.estimators["native_fls_orbit"].as_posix().endswith(
        ".local/b0-fls-front/okvis_node")
    assert cfg.estimators["svini2_optimized"].is_absolute()


def test_estimator_requires_existing_file(tmp_path):
    cfg_dir = tmp_path / "configs" / "bringup"
    shutil.copytree(BRINGUP_DIR, cfg_dir)
    exe = tmp_path / ".local" / "releases" / "svin2-img1230" / "okvis_node"
    exe.parent.mkdir(parents=True)
    exe.write_text("stub", encoding="utf-8")
    cfg = load_bringup("sim_b0", config_dir=cfg_dir, repo_root=tmp_path)
    assert cfg.estimator("svini2_sonar_factors", required=True) == exe
    assert cfg.estimator("native_fls_orbit") is None
    with pytest.raises(ValueError, match="not found"):
        cfg.estimator("native_fls_orbit", required=True)
    with pytest.raises(ValueError, match="not configured"):
        cfg.estimator("no_such_estimator", required=True)


def test_real_bringup_is_planned_and_rejected_by_runner():
    cfg = load_bringup("real_b0")
    assert cfg.mode == "real"
    assert cfg.source == "hardware"
    assert not cfg.runnable
    assert cfg.estimators == {}
    with pytest.raises(NotImplementedError, match="real_b0"):
        cfg.require_runnable()


def test_unknown_bringup_lists_available():
    with pytest.raises(FileNotFoundError, match="sim_b0"):
        load_bringup("does_not_exist")


def test_invalid_bringup_fields_rejected(tmp_path):
    cfg_dir = tmp_path / "bringup"
    cfg_dir.mkdir()
    text = (BRINGUP_DIR / "sim_b0.yaml").read_text(encoding="utf-8")
    (cfg_dir / "sim_b0.yaml").write_text(
        text.replace("default_sonar_profile: echo_omniscan3d",
                     "default_sonar_profile: no_such_profile"),
        encoding="utf-8")
    with pytest.raises(ValueError, match="default_sonar_profile"):
        load_bringup("sim_b0", config_dir=cfg_dir)
    (cfg_dir / "sim_b0.yaml").write_text(
        text.replace("mode: simulation", "mode: underwater"), encoding="utf-8")
    with pytest.raises(ValueError, match="mode"):
        load_bringup("sim_b0", config_dir=cfg_dir)
    (cfg_dir / "sim_b0.yaml").write_text(
        text.replace("name: sim_b0", "name: other"), encoding="utf-8")
    with pytest.raises(ValueError, match="does not match"):
        load_bringup("sim_b0", config_dir=cfg_dir)
