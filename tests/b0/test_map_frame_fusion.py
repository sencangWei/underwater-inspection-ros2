import numpy as np
import pytest

from b0.localization.map_frame_fusion import MapFusionConfig, fuse_map_to_odom


def test_single_source_passthrough():
    rtab = fuse_map_to_odom([0.2, -0.1, 0.03], None)
    assert rtab.source == "rtab_only"
    np.testing.assert_allclose(rtab.pose, [0.2, -0.1, 0.03])
    echo = fuse_map_to_odom(None, [0.1, 0.2, -0.04])
    assert echo.source == "echo_only"
    np.testing.assert_allclose(echo.pose, [0.1, 0.2, -0.04])
    with pytest.raises(ValueError):
        fuse_map_to_odom(None, None)


def test_weighted_fusion_averages_translation_and_wrapped_yaw():
    rtab = np.array([0.2, -0.1, 3.1])
    echo = np.array([0.0, 0.2, -3.0])
    result = fuse_map_to_odom(
        rtab, echo,
        MapFusionConfig(echo_weight=0.5, max_source_rotation_rad=4.0,
                        max_discrepancy_rotation_rad=4.0,
                        max_discrepancy_translation_m=1.0))
    assert result.source == "fused"
    assert result.pose[0] == pytest.approx(0.1)
    assert result.pose[1] == pytest.approx(0.05)
    expected_yaw = 3.1 + 0.5 * np.arctan2(
        np.sin(-3.0 - 3.1), np.cos(-3.0 - 3.1))
    expected_yaw = np.arctan2(np.sin(expected_yaw), np.cos(expected_yaw))
    assert result.pose[2] == pytest.approx(expected_yaw, abs=1e-9)
    assert result.discrepancy_translation_m == pytest.approx(
        np.linalg.norm(echo[:2] - rtab[:2]), abs=0.05)


def test_discrepancy_gate_selects_smaller_correction():
    config = MapFusionConfig(max_discrepancy_translation_m=0.1,
                             max_discrepancy_rotation_rad=0.05)
    result = fuse_map_to_odom([0.1, -0.3, 0.0], [0.0, 0.0, 0.0], config)
    assert result.source == "discrepancy_echo_selected"
    np.testing.assert_allclose(result.pose, [0.0, 0.0, 0.0])
    assert result.discrepancy_translation_m == pytest.approx(0.316228, abs=1e-5)
    result = fuse_map_to_odom([0.0, 0.0, 0.0], [0.2, 0.0, 0.0], config)
    assert result.source == "discrepancy_rtab_selected"
    np.testing.assert_allclose(result.pose, [0.0, 0.0, 0.0])
    result = fuse_map_to_odom([0.0, 0.0, 0.04], [0.0, 0.0, -0.04], config)
    assert result.source == "discrepancy_rtab_selected"


def test_zero_echo_weight_is_rtab_only_even_on_disagreement():
    config = MapFusionConfig(echo_weight=0.0, max_discrepancy_translation_m=0.1,
                             max_discrepancy_rotation_rad=0.05)
    result = fuse_map_to_odom([0.1, -0.3, 0.0], [0.0, 0.0, 0.0], config)
    assert result.source == "rtab_only"
    np.testing.assert_allclose(result.pose, [0.1, -0.3, 0.0])
    with pytest.raises(ValueError):
        fuse_map_to_odom(None, [0.0, 0.0, 0.0], config)


def test_source_plausibility_gate_drops_outlier():
    config = MapFusionConfig(max_source_translation_m=0.4,
                             max_source_rotation_rad=0.05)
    result = fuse_map_to_odom([0.9, 0.0, 0.0], [0.05, 0.0, 0.0], config)
    assert result.source == "echo_only"
    np.testing.assert_allclose(result.pose, [0.05, 0.0, 0.0])
    with pytest.raises(ValueError):
        fuse_map_to_odom([0.9, 0.0, 0.0], [0.0, 0.0, 0.6], config)


def test_invalid_fusion_weight_rejected():
    with pytest.raises(ValueError):
        MapFusionConfig(echo_weight=1.5)
    with pytest.raises(ValueError):
        fuse_map_to_odom([0.0, 0.0, 0.0], [np.nan, 0.0, 0.0])


def test_enabling_search_does_not_certify_an_ordinary_echo_loop():
    cfg = MapFusionConfig(echo_weight=0., trusted_echo_relocalization=True)
    rtab = [0.011413, 0.009060, -0.001622]
    echo = [-0.140440, 0.032115, 0.003497]
    assert fuse_map_to_odom(rtab, echo, cfg).source == "rtab_only"
    assert fuse_map_to_odom(rtab, echo, cfg, echo_relocalized=True).source == "trusted_echo_selected"
    assert fuse_map_to_odom([0.45, 0., 0.], echo, cfg).source == "echo_only"
    with pytest.raises(ValueError):
        fuse_map_to_odom([0.45, 0., 0.], [0.6, 0., 0.], cfg)
    assert fuse_map_to_odom(rtab, [0.6, 0., 0.], cfg, echo_relocalized=True).source == "trusted_echo_selected"
    off = MapFusionConfig(echo_weight=0.)
    assert fuse_map_to_odom(rtab, echo, off, echo_relocalized=True).source == "rtab_only"
