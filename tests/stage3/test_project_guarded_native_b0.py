from pathlib import Path
import sys

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "stage3"))
from project_guarded_native_b0 import (
    BODY, CLOCK_TOPIC, MAP_TOPIC, ODOM, TF_TOPIC, bag_parts, open_bag_part, project_slab, slab_indices, write_bag,
)


def test_depth_alignment_and_cell_overlap():
    assert slab_indices(2.5, 0.5, 0.1) == (-30, -20)
    assert slab_indices(2.5, 0.55, 0.1) == (-31, -19)
    assert slab_indices(0.0, 0.1, 0.1) == (-1, 1)
    with pytest.raises(ValueError, match='positive'):
        slab_indices(2.5, 0, .1)


def test_partial_column_is_unknown_and_occupied_overrides():
    cells = np.array([
        [-1, 2, -4], [-1, 2, -3],  # Both slab cells free.
        [0, 2, -4],               # Partial only.
        [1, 2, -4], [1, 2, -3],   # Occupied despite some free.
        [2, 2, -5], [2, 2, -2],   # Occupied outside slab only.
        [3, 2, -3],               # Single occupied leaf with unknown neighbor.
    ])
    occupied = np.array([0, 0, 0, 0, 1, 1, 1, 1], dtype=bool)
    grid = project_slab(cells, occupied, (2, -1, 3, 3), (-4, -2))
    assert grid.tolist() == [[0, -1, 100, -1, 100], [-1, -1, -1, -1, -1]]


def test_projection_bag_payload_preserves_clock_stamps_and_unique_flu_tf(tmp_path):
    deserialize = pytest.importorskip('rclpy.serialization').deserialize_message
    serialize = pytest.importorskip('rclpy.serialization').serialize_message
    Clock = pytest.importorskip('rosgraph_msgs.msg').Clock
    OccupancyGrid = pytest.importorskip('nav_msgs.msg').OccupancyGrid
    TFMessage = pytest.importorskip('tf2_msgs.msg').TFMessage
    pytest.importorskip('rosbag2_py')

    bag = tmp_path/'derived'
    start, tail = Clock(), Clock()
    start.clock.sec, tail.clock.sec = 10, 12
    stamp = 10_000_000_000
    clocks = [(stamp, serialize(start)), (12_000_000_000, serialize(tail))]
    poses = {stamp: (np.array([1., -2., -3.]), Rotation.identity(), 'epoch')}
    frames = [(stamp, .1, np.array([[-1, 0, -3], [0, 0, -4], [0, 0, -3]]),
               np.array([1, 0, 0], dtype=bool))]
    stats = write_bag(bag, clocks, poses, frames, (0, -1, 1, 1), (-4, -2), .1)
    assert stats == [dict(source_ns=stamp, occupied=1, free=1, unknown=4)]
    with open_bag_part(bag_parts(bag)[0]) as db:
        rows = db.execute('SELECT t.name, m.timestamp, m.data FROM messages m '
                          'JOIN topics t ON t.id=m.topic_id ORDER BY m.timestamp, m.id').fetchall()
        qos = db.execute('SELECT offered_qos_profiles FROM topics WHERE name=?', (MAP_TOPIC,)).fetchone()[0]
    assert 'reliability: 1' in qos and 'durability: 1' in qos
    assert [(topic, tick) for topic, tick, _ in rows] == [
        (CLOCK_TOPIC, stamp), (TF_TOPIC, stamp), (MAP_TOPIC, stamp), (CLOCK_TOPIC, clocks[-1][0]),
    ]
    assert rows[0][2] == clocks[0][1] and rows[-1][2] == clocks[-1][1]
    pose, = deserialize(rows[1][2], TFMessage).transforms
    assert (pose.header.frame_id, pose.child_frame_id) == (ODOM, BODY)
    assert (pose.header.stamp.sec, pose.header.stamp.nanosec) == (10, 0)
    assert (pose.transform.translation.x, pose.transform.translation.y, pose.transform.translation.z) == (1, -2, -3)
    grid = deserialize(rows[2][2], OccupancyGrid)
    assert (grid.header.frame_id, grid.header.stamp.sec, grid.header.stamp.nanosec) == (ODOM, 10, 0)
    assert grid.info.origin.position.x == pytest.approx(-.1)
    assert (grid.info.height, grid.info.width) == (2, 3)
    assert list(grid.data) == [100, 0, -1, -1, -1, -1]
