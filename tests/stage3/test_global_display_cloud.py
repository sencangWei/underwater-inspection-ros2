import numpy as np

from global_display_cloud import DisplayCloud, POINT, write_ply


def sample(x, color=0x123456):
    points = np.zeros(len(x), dtype=POINT)
    points['xyz'][:, 0] = x
    points['rgb'] = color
    return points


def test_distinct_frames_only_and_keep_observed_xyz_rgb(tmp_path):
    cloud = DisplayCloud(4)
    cloud.add(5, sample([-.005, -.008, .001]))
    cloud.add(5, sample([-.006, .003]))
    cloud.add(4, sample([-.006, .003]))
    origin = np.zeros((1, 3))
    assert not len(cloud.supported(origin))
    cloud.add(6, sample([-.01, .009], 0xffffff))
    result = cloud.supported(origin)
    np.testing.assert_array_equal(result, sample([-.005, .001]))
    path = tmp_path/'points.ply'
    write_ply(path, result)
    raw = path.read_bytes().split(b'end_header\n')[1]
    assert len(raw) == 30 and raw[12:15] == bytes.fromhex('123456')


def test_latest_occupancy_filters_display_without_mutating_history():
    cloud = DisplayCloud(4)
    for stamp in [1, 2]:
        cloud.add(stamp, sample([1.0, 2.0, np.nan]))
    assert not len(cloud.supported(np.empty((0, 3))))
    assert len(cloud.supported([[1.14, 0, 0]])) == 1
    assert not len(cloud.supported([[1.16, 0, 0]]))
    np.testing.assert_array_equal(cloud.supported([[2., 0, 0]]), sample([2.]))


def test_capacity_does_not_evict_or_alias_existing_cells():
    cloud = DisplayCloud(2)
    cloud.add(1, sample([.01, .05]))
    cloud.add(2, sample([.01, .05, 3.]))
    assert len(cloud.slots) == 2 and cloud.full
    assert len(cloud.supported(np.zeros((1, 3)))) == 2
    cloud.add(3, sample([]))
    assert len(cloud.slots) == 2


def test_ros_frame_stamp_and_packed_rgb():
    from live_probability_map import ProbabilityMapNode

    pts = np.zeros((1, 4), dtype='<f4')
    pts[:, :3] = [.03, .25, -1.2]
    pts.view('u1')[:, 12:15] = [0x56, 0x34, 0x12]
    msg = ProbabilityMapNode._cloud_message(None, pts, 2_000_000_030)
    assert msg.header.frame_id == 'stage3_odom'
    assert (msg.header.stamp.sec, msg.header.stamp.nanosec) == (2, 30)
    assert msg.point_step == msg.row_step == 16
    result = np.frombuffer(msg.data, POINT)
    assert result['rgb'].item() == 0x123456
    np.testing.assert_array_equal(result['xyz'], pts[:, :3])
