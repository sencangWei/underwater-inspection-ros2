from pathlib import Path
import sys

import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from run_b0_live_rtabmap import LIVE_TF, LIVE_TF_STATIC, MAP_CONFIG
from run_b0_rtab_rate_replay import OCTOMAP_3D_TOPIC, PLAY_TOPICS, RECORD_TOPICS, config_for, metadata_counts


def test_replay_uses_only_original_observations_and_preserves_private_frames():
    assert set(PLAY_TOPICS) == {
        '/clock',
        '/bluerov2/stereo/left/image_color', '/bluerov2/stereo/right/image_color',
        '/bluerov2/stereo/left/camera_info', '/bluerov2/stereo/right/camera_info',
        '/stage2/feedback/status', '/stage2/feedback/odometry',
    }
    assert set(PLAY_TOPICS) & set(RECORD_TOPICS) == {'/clock'}
    assert {
        '/stage3/map/info', '/stage3/map/octomap_grid', '/stage3/provisional/odometry',
        '/stage3/stereo/left/camera_info', '/stage3/stereo/right/camera_info',
        LIVE_TF, LIVE_TF_STATIC,
    } <= set(RECORD_TOPICS)
    assert not any(topic.endswith(('/image_color','/image_rect','/cloud_map')) for topic in RECORD_TOPICS)
    assert OCTOMAP_3D_TOPIC == '/stage3/map/octomap_full'
    assert OCTOMAP_3D_TOPIC not in {*PLAY_TOPICS, *RECORD_TOPICS}


def test_rate_preset_changes_one_typed_parameter_only():
    baseline = config_for('default')
    assert baseline == yaml.safe_load(MAP_CONFIG)
    tuned = config_for('linear-half')['/**']['ros__parameters']
    assert tuned.pop('RGBD/LinearUpdate') == '0.05'
    assert tuned == baseline['/**']['ros__parameters']
    assert all(isinstance(value, str) for value in tuned.values())
    faster = config_for('linear-half-2hz')['/**']['ros__parameters']
    assert faster.pop('Rtabmap/DetectionRate') == '2'
    assert faster == config_for('linear-half')['/**']['ros__parameters']


def test_raytrace_changes_only_one_opt_in_rtabmap_parameter():
    baseline = config_for('linear-half-2hz')
    tested = config_for('linear-half-2hz',octomap_raytrace=True)
    assert tested['/**']['ros__parameters'].pop('Grid/RayTracing') == 'true'
    assert tested == baseline


def test_count_reads_actual_message_totals(tmp_path):
    doc = {'rosbag2_bagfile_information': {'topics_with_message_count': [
        {'topic_metadata': {'name': '/stage3/map/info'}, 'message_count': 24},
        {'topic_metadata': {'name': '/stage3/map/octomap_grid'}, 'message_count': 0},
    ]}}
    metadata = tmp_path/'metadata.yaml'
    metadata.write_text(yaml.safe_dump(doc))
    assert metadata_counts(metadata) == {'/stage3/map/info': 24, '/stage3/map/octomap_grid': 0}
