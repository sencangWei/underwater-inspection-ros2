from pathlib import Path
import json
import sys
from types import SimpleNamespace

import pytest
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "stage3"))
sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "tools/export"))
from export_b0_octomap_3d import check_native_file, check_replay, map_stamp
from run_b0_rtab_rate_replay import OCTOMAP_3D_TOPIC, PLAY_TOPICS, SOURCE_NAME


def test_export_frame_source_time_and_full_tree_contract():
    head = SimpleNamespace(frame_id='stage3_map', stamp=SimpleNamespace(sec=2, nanosec=7))
    msg = SimpleNamespace(binary=False, id='ColorOcTree', header=head, resolution=.1, data=b'native')
    assert map_stamp(msg) == 2_000_000_007
    for field, value in [('binary', True), ('id', 'OcTree'), ('resolution', float('nan')), ('data', b'')]:
        with pytest.raises(ValueError, match='full ColorOcTree'):
            map_stamp(SimpleNamespace(**{**vars(msg), field: value}))
    msg.header.frame_id = 'world_ned'
    with pytest.raises(ValueError, match='stage3_map'):
        map_stamp(msg)


def test_export_admits_only_completed_estimated_b0_inputs(tmp_path):
    bag = tmp_path/'derived'
    bag.mkdir()
    metadata = {'relative_file_paths': ['derived_0.db3'], 'topics_with_message_count': [
        {'topic_metadata': {'name': OCTOMAP_3D_TOPIC, 'type': 'octomap_msgs/msg/Octomap'}, 'message_count': 2},
    ]}
    (bag/'metadata.yaml').write_text(yaml.safe_dump({'rosbag2_bagfile_information': metadata}))
    report = {'source': '/original/'+SOURCE_NAME, 'completed': True, 'octomap_3d': True,
              'octomap_raytrace': True, 'playback_topics': PLAY_TOPICS}
    manifest = tmp_path/'run_metadata.json'
    manifest.write_text(json.dumps(report))
    assert check_replay(tmp_path)[1:] == ([bag/'derived_0.db3'], 2)
    manifest.write_text(json.dumps({**report, 'playback_topics': (*PLAY_TOPICS, '/bluerov2/odometry')}))
    with pytest.raises(ValueError, match='estimated-only'):
        check_replay(tmp_path)


def test_native_file_keeps_exact_payload_not_only_occupied_points(tmp_path):
    path = tmp_path/'example.ot'
    payload = b'native\x00\xff'
    path.write_bytes(b'# Octomap OcTree file\nid ColorOcTree\nsize 1\nres 0.1\ndata\n'+payload)
    check_native_file(path, payload)
    with pytest.raises(ValueError, match='round trip'):
        check_native_file(path, payload[:-1])
