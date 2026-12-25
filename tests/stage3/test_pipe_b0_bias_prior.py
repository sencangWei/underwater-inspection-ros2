from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "stage3"))
import run_b0_multiview_survey as survey


PROFILE = """imu_params:
  sigma_bg: 0.03
  sigma_ba: 0.1
  sigma_gw_c: 4.0e-06
  sigma_aw_c: 4.0e-05
isSonarUsed: true
"""


def test_bias_prior_only_changes_initial_uncertainty(tmp_path):
    path = tmp_path / 'app.yaml'
    path.write_text(PROFILE)
    survey.apply_b0_bias_prior(path)
    assert path.read_text() == PROFILE.replace('0.03', '0.0002').replace('0.1', '0.002')


@pytest.mark.parametrize('profile', [PROFILE.replace('0.1', '0.2'), PROFILE + '  sigma_bg: 0.03\n'])
def test_reject_unexpected_profile_before_writing(tmp_path, profile):
    path = tmp_path / 'app.yaml'
    path.write_text(profile)
    with pytest.raises(ValueError, match='IMU prior'):
        survey.apply_b0_bias_prior(path)
    assert path.read_text() == profile


def test_prior_requires_b0_realtime_bay(monkeypatch, capsys):
    monkeypatch.setattr(sys, 'argv', ['survey', '--pipe-b0-bias-prior'])
    with pytest.raises(SystemExit) as error:
        survey.main()
    assert error.value.code == 2
    assert 'requires B0 original-rate' in capsys.readouterr().err


def test_pillar_gyro_prior_preserves_accel_and_process_noise(tmp_path):
    path = tmp_path / 'app.yaml'
    path.write_text(PROFILE)
    survey.apply_b0_bias_prior(path, gyro_only=True)
    assert path.read_text() == PROFILE.replace('0.03', '0.0002')


def test_pillar_gyro_prior_requires_rings(monkeypatch, capsys):
    monkeypatch.setattr(sys, 'argv', ['survey', '--pillar-gyro-prior'])
    with pytest.raises(SystemExit) as error:
        survey.main()
    assert error.value.code == 2
    assert 'requires B0 pillar rings' in capsys.readouterr().err


def test_pillar_iteration_probe_only_changes_callback_minimum(tmp_path):
    config = tmp_path / 'application.yaml'
    source = 'ceres_options:\n  minIterations: 3\n  maxIterations: 20\n  timeLimit: 0.035\n'
    config.write_text(source)
    survey.apply_pillar_iteration_probe(config)
    assert config.read_text() == source.replace('minIterations: 3', 'minIterations: 20')
    for invalid in (config.read_text(), source.replace('20', '4'), source+'  minIterations: 3\n'):
        config.write_text(invalid)
        with pytest.raises(ValueError):
            survey.apply_pillar_iteration_probe(config)
        assert config.read_text() == invalid


def test_accel_prior_isolated_from_gyro_and_process_noise(tmp_path):
    path = tmp_path / 'app.yaml'
    path.write_text(PROFILE)
    survey.apply_b0_bias_prior(path, accel_only=True)
    assert path.read_text() == PROFILE.replace('0.1', '0.002')
    with pytest.raises(ValueError, match='conflicting'):
        survey.apply_b0_bias_prior(path, gyro_only=True, accel_only=True)


def test_accel_prior_requires_highlight_trial(monkeypatch, capsys):
    monkeypatch.setattr(sys, 'argv', ['survey', '--b0-accel-prior'])
    with pytest.raises(SystemExit) as error:
        survey.main()
    assert error.value.code == 2
    assert 'requires isolated B0 highlight' in capsys.readouterr().err


def test_b0_window_changes_only_recent_frame_count(tmp_path):
    path = tmp_path / 'app.yaml'
    text = PROFILE + 'numKeyframes: 5\nnumImuFrames: 3\n'
    path.write_text(text)
    survey.apply_b0_imu_window(path)
    assert path.read_text() == text.replace('numImuFrames: 3', 'numImuFrames: 5')
    for invalid in (PROFILE, text + 'numImuFrames: 3\n', path.read_text()):
        path.write_text(invalid)
        with pytest.raises(ValueError, match='IMU window'):
            survey.apply_b0_imu_window(path)
        assert path.read_text() == invalid


def test_five_frames_requires_accel_trial(monkeypatch, capsys):
    monkeypatch.setattr(sys, 'argv', ['survey', '--b0-five-frames'])
    with pytest.raises(SystemExit) as error:
        survey.main()
    assert error.value.code == 2
    assert 'requires B0 accelerometer prior' in capsys.readouterr().err


def test_tail_trace_requires_five_frame_trial(monkeypatch, capsys):
    monkeypatch.setattr(sys, 'argv', ['survey', '--b0-tail-trace'])
    with pytest.raises(SystemExit) as error:
        survey.main()
    assert error.value.code == 2
    assert 'requires five-frame B0' in capsys.readouterr().err


def test_reserve_requires_timing_parent(monkeypatch, capsys):
    monkeypatch.setattr(sys, 'argv', ['survey', '--b0-reserve'])
    with pytest.raises(SystemExit) as error:
        survey.main()
    assert error.value.code == 2
    assert 'reserve requires B0 tail trace' in capsys.readouterr().err


def test_b0_snapshot_uses_final_verified_manifest(tmp_path):
    import json
    from hashlib import sha256

    parent = b'{"candidate_sha256": "original"}'
    for name in ('highlight', 'tail', 'reserve'):
        binary = tmp_path/name
        binary.write_bytes(name.encode())
        path = tmp_path/(name+'.json')
        path.write_text(json.dumps(dict(candidate=str(binary), passed=True,
                                       candidate_sha256=sha256(binary.read_bytes()).hexdigest(),
                                       parent_sha256=json.loads(parent)['candidate_sha256'])))
        actual, parent = survey.verified_b0_trial(path, parent)
        assert actual == binary
        assert parent == path.read_bytes()
        with pytest.raises(ValueError, match='invalid B0 trial'):
            survey.verified_b0_trial(path, parent)
    binary.write_bytes(b'changed')
    with pytest.raises(ValueError, match='invalid B0 trial'):
        survey.verified_b0_trial(path, (tmp_path/'tail.json').read_bytes())


@pytest.mark.parametrize('flags', [[], ['--b0-five-frames', '--b0-tail-trace']])
def test_b0_consensus_isolated(monkeypatch, capsys, flags):
    monkeypatch.setattr(sys, 'argv', ['survey', '--b0-consensus-audit', *flags])
    with pytest.raises(SystemExit) as error:
        survey.main()
    assert error.value.code == 2
    assert 'consensus audit requires isolated' in capsys.readouterr().err


@pytest.mark.parametrize('flags', [[], ['--b0-five-frames', '--b0-tail-trace'],
                                   ['--b0-five-frames', '--b0-consensus-audit']])
def test_b0_review_isolated(monkeypatch, capsys, flags):
    monkeypatch.setattr(sys, 'argv', ['survey', '--b0-consensus-review', *flags])
    with pytest.raises(SystemExit) as error:
        survey.main()
    assert error.value.code == 2
    assert 'consensus review requires isolated' in capsys.readouterr().err


@pytest.mark.parametrize("prescan,expected", [
    (False, "pier capture needs"),
    (True, "accelerometer trial requires isolated B0 highlight setup"),
])
def test_only_prescan_accepts_live_detour_accel_trial(monkeypatch, capsys, prescan, expected):
    # The conflicting gyro flag stops both paths before any simulation starts.
    args = ["survey", "--guarded-sweep", "detour", "--b0-live-orbit",
            "--pillar-fls", "--pillar-corners", "--pillar-estimator", "vio-pressure",
            "--b0-highlight-limit", "--pillar-half-rate", "--pillar-fls-hz", "20",
            "--b0-imu-hz", "200", "--b0-physics-hz", "200",
            "--b0-accel-prior", "--pillar-gyro-prior"]
    if prescan:
        args.append("--detour-prescan")
    monkeypatch.setattr(sys, "argv", args)
    with pytest.raises(SystemExit) as error:
        survey.main()
    assert error.value.code == 2
    assert expected in capsys.readouterr().err


def test_offset_requires_prescan(monkeypatch, capsys):
    monkeypatch.setattr(sys, 'argv', ['survey', '--detour-offset'])
    with pytest.raises(SystemExit) as error:
        survey.main()
    assert error.value.code == 2
    assert 'detour offset requires prescan' in capsys.readouterr().err
