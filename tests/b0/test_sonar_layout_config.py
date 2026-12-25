"""Config-driven simulated sonar layouts (configs/sensors/*.yaml)."""

import math
import shutil

import pytest

from b0.adapters.sim_stonefish import sonar_layout_config as cfg


EXPECTED_PROFILES = ("echo_omniscan3d", "legacy")


def test_profile_names_lists_yaml_profiles():
    assert cfg.profile_names() == EXPECTED_PROFILES


def test_echo_profile_matches_hardware_datasheet_geometry():
    data = cfg.load_profile("echo_omniscan3d")
    assert data["profile"] == "echo_omniscan3d"
    fls, port, stbd = data["sensors"]
    assert fls["name"] == "optical_acoustic_fls"
    assert (fls["beams"], fls["bins"]) == (256, 256)
    assert (fls["horizontal_fov"], fls["vertical_fov"]) == (120.0, 1.0)
    assert (fls["range_min"], fls["range_max"], fls["rate_hz"]) == (0.2, 30.0, 10.0)
    assert fls["xyz"] == (0.24, 0.0, 0.04)
    assert fls["rpy"] == pytest.approx((math.pi / 2, 0.0, math.pi / 2))
    assert (fls["neighbor_bins"], fls["hardware_vertical_fov_deg"],
            fls["hardware_rate_hz"]) == (2, 20.0, 25.0)
    for spec, side, yaw_deg in ((port, "port", -45.0), (stbd, "stbd", 45.0)):
        assert spec["name"] == f"omniscan3d_{side}"
        assert spec["topic"] == f"/bluerov2/omniscan3d/{side}/image"
        assert spec["xyz"] == (0.0, 0.0, 0.22)
        assert spec["rpy"] == pytest.approx(
            (0.0, math.radians(78.0), math.radians(yaw_deg)), abs=1e-9)
        assert (spec["beams"], spec["bins"], spec["horizontal_fov"],
                spec["vertical_fov"]) == (128, 256, 90.0, 0.8)


def test_legacy_profile_and_rate_override():
    data = cfg.load_profile("legacy")
    assert data["allow_any_rate"] is True
    assert data["capabilities"] == {"native_fls_orbit": True}
    assert cfg.load_profile("echo_omniscan3d")["allow_any_rate"] is False
    assert cfg.load_profile("echo_omniscan3d")["capabilities"] == {"svini2_sonar_factors": True}
    (fls,) = data["sensors"]
    assert (fls["beams"], fls["bins"], fls["horizontal_fov"],
            fls["vertical_fov"]) == (128, 256, 90.0, 0.8)
    assert (fls["range_min"], fls["range_max"], fls["rate_hz"],
            fls["neighbor_bins"]) == (0.3, 6.0, 6.0, 3)
    assert fls["rpy"] == pytest.approx((0.0, -math.pi / 3, -math.pi))
    assert cfg.load_profile("legacy", rate_hz=4.0)["sensors"][0]["rate_hz"] == 4.0


def test_mount_change_is_yaml_only(tmp_path):
    source = (cfg.CONFIG_DIR / "echo_omniscan3d.yaml").read_text(encoding="utf-8")
    edited = source.replace("xyz_base_frd_m: [0.24, 0.0, 0.04]",
                            "xyz_base_frd_m: [0.30, 0.0, 0.10]")
    (tmp_path / "echo_omniscan3d.yaml").write_text(edited, encoding="utf-8")
    data = cfg.load_profile("echo_omniscan3d", config_dir=tmp_path)
    assert data["sensors"][0]["xyz"] == (0.30, 0.0, 0.10)


def test_unknown_profile_lists_available():
    with pytest.raises(ValueError, match="available"):
        cfg.load_profile("does_not_exist")


def test_invalid_profile_name_rejected(tmp_path):
    text = (cfg.CONFIG_DIR / "legacy.yaml").read_text(encoding="utf-8")
    (tmp_path / "legacy.yaml").write_text(
        text.replace("profile: legacy", "profile: wrong"), encoding="utf-8")
    with pytest.raises(ValueError, match="does not match"):
        cfg.load_profile("legacy", config_dir=tmp_path)


def test_non_boolean_capability_rejected(tmp_path):
    text = (cfg.CONFIG_DIR / "legacy.yaml").read_text(encoding="utf-8")
    (tmp_path / "legacy.yaml").write_text(
        text.replace("  native_fls_orbit: true", "  native_fls_orbit: [yes]"),
        encoding="utf-8")
    with pytest.raises(ValueError, match="capabilities"):
        cfg.load_profile("legacy", config_dir=tmp_path)


def test_sonar_hardware_layout_for_reads_yaml():
    import sonar_hardware as hardware

    data = cfg.load_profile("echo_omniscan3d")
    layout = hardware.layout_for("echo_omniscan3d")
    assert layout.profile == "echo_omniscan3d"
    assert layout.fls.xyz == data["sensors"][0]["xyz"]
    assert layout.fls.rpy == pytest.approx(data["sensors"][0]["rpy"])
    assert hardware.PROFILES == cfg.profile_names()
    assert hardware.layout_for("legacy", rate_hz=4.0).fls.rate_hz == 4.0


def test_adapters_build_profiles_from_yaml(tmp_path, monkeypatch):
    from b0.adapters.sim_stonefish import echo_adapter, omni_adapter

    echo = echo_adapter.echo_profile()
    assert echo.sensor_id == "echo"
    assert echo.frame_id == cfg.BODY_FRAME_ID == "b0_base_link_flu"
    assert echo.beams == 256
    assert echo.mount_xyz_m == pytest.approx((0.24, 0.0, -0.04))
    assert echo.hardware_rate_hz == 25.0
    assert echo_adapter.ECHO_BODY_FRAME_ID == "b0_base_link_flu"
    assert omni_adapter.OMNISCAN3D_SCAN_TOPICS == (
        "/b0/sensors/sonar/omniscan3d_port/scan",
        "/b0/sensors/sonar/omniscan3d_stbd/scan",
    )
    port = omni_adapter.omni_profile("port")
    assert port.sensor_id == "omniscan3d_port"
    assert port.source_frame_id == "bluerov2/omniscan3d_port"
    assert port.mount_xyz_m == pytest.approx((0.0, 0.0, -0.22))

    for name in ("legacy.yaml", "echo_omniscan3d.yaml"):
        shutil.copy(cfg.CONFIG_DIR / name, tmp_path / name)
    text = (tmp_path / "echo_omniscan3d.yaml").read_text(encoding="utf-8")
    text = (text.replace("xyz_base_frd_m: [0.24, 0.0, 0.04]",
                         "xyz_base_frd_m: [0.30, 0.0, 0.10]")
                .replace("horizontal_fov_deg: 120.0", "horizontal_fov_deg: 110.0"))
    (tmp_path / "echo_omniscan3d.yaml").write_text(text, encoding="utf-8")
    monkeypatch.setattr(cfg, "CONFIG_DIR", tmp_path)
    moved = echo_adapter.echo_profile()
    assert moved.mount_xyz_m == pytest.approx((0.30, 0.0, -0.10))
    assert moved.horizontal_fov_rad == pytest.approx(math.radians(110.0))


def test_new_yaml_profile_is_recognised_without_code_change(tmp_path, monkeypatch):
    import sonar_hardware as hardware

    for name in ("legacy.yaml", "echo_omniscan3d.yaml"):
        shutil.copy(cfg.CONFIG_DIR / name, tmp_path / name)
    text = (cfg.CONFIG_DIR / "legacy.yaml").read_text(encoding="utf-8")
    text = (text.replace("profile: legacy", "profile: third_sonar")
                .replace("allow_any_rate: true", "allow_any_rate: false")
                .replace("rate_hz: 6.0", "rate_hz: 8.0")
                .replace("sensor_id: legacy", "sensor_id: third_sonar")
                .replace("scan_topic: /b0/sensors/sonar/legacy/scan",
                         "scan_topic: /b0/sensors/sonar/third_sonar/scan")
                .replace("topic: /bluerov2/optical_acoustic_fls/image",
                         "topic: /bluerov2/third_sonar/image"))
    (tmp_path / "third_sonar.yaml").write_text(text, encoding="utf-8")
    monkeypatch.setattr(cfg, "CONFIG_DIR", tmp_path)
    monkeypatch.setattr(hardware, "PROFILES",
                        ("echo_omniscan3d", "legacy", "third_sonar"))

    layout = hardware.layout_for("third_sonar")
    assert layout.fls.rate_hz == 8.0
    assert layout.fls.sensor_id == "third_sonar"
    assert layout.fls.scan_topic == "/b0/sensors/sonar/third_sonar/scan"
    assert layout.recording_topics == ("/bluerov2/third_sonar/image",)
    scene = tmp_path / "robot.scn"
    scene.write_text('<scenario><robot><sensor name="msis" type="msis"/></robot></scenario>')
    hardware.install(scene, "third_sonar")
    loaded = hardware.read_layout(scene)
    assert loaded.profile == "third_sonar"
    assert loaded.fls.topic == "/bluerov2/third_sonar/image"
