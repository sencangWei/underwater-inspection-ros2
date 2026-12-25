import math

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from stage3.reconstruct_sonar_outline import (
    MAX_GAP_NS, Pose, PoseTimeline, SweepCounter, logged_statuses, place_center,
    repeat_support,
)


def status(source_clock_ns, source_ns, *, valid=True, publish=True, epoch='one'):
    return dict(feedback_source='svin2', truth_comparison=False, clock_map_id=epoch,
                source_clock_ns=source_clock_ns, source_ns=source_ns,
                time_status='valid' if valid else 'invalid', full_state_valid=valid,
                odometry_published=publish)


def test_status_fence_keeps_only_published_admissions_and_prevents_gap_bridge():
    allowed, invalid, epoch = logged_statuses([
        status(0, None, valid=False, publish=False),
        status(100, 100),
        status(104, 100, publish=False),
        status(115, 100, valid=False, publish=False),
        status(120, 119),
    ])
    assert (allowed, invalid, epoch) == ({100: 1, 119: 2}, ((0, 100), (115, 120)), 'one')
    p = PoseTimeline([Pose(t, s, (0., 0., 0.), (0., 0., 0., 1.)) for t, s in allowed.items()], invalid)
    assert p.at(114) == (None, 'crosses_invalid_feedback_segment')
    assert p.at(116) == (None, 'invalid_feedback_clock_interval')
    assert p.at(119) == (None, 'invalid_feedback_clock_interval')


def test_declines_clock_epoch_change_instead_of_mixing_two_local_gauges():
    with pytest.raises(ValueError, match='clock-map epochs'):
        logged_statuses([status(100, 90), status(102, 101, epoch='two')])


def test_exact_interpolated_and_missing_poses_respect_source_time():
    samples = [Pose(100_000_000, 1, (0., 0., 0.), (0., 0., 0., 1.)),
               Pose(200_000_000, 1, (2., 0., .5), tuple(Rotation.from_euler('z', 90, degrees=True).as_quat())),
               Pose(200_000_001+MAX_GAP_NS, 1, (3., 0., 1.), (0., 0., 0., 1.))]
    timeline = PoseTimeline(samples, ())
    assert timeline.at(99_999_999) == (None, 'no_pose_bracket')
    assert timeline.at(samples[-1].tick_ns+1) == (None, 'no_pose_bracket')
    assert timeline.at(250_000_000) == (None, 'pose_gap_over_limit')
    assert timeline.at(100_000_000)[1] == 'exact_pose'
    pose, gate = timeline.at(150_000_000)
    assert gate == 'interpolated_pose'
    assert pose[0] == pytest.approx((1., 0., .25))
    assert pose[1].apply([1., 0., 0.]) == pytest.approx((math.sqrt(.5), math.sqrt(.5), 0.))
    assert pose[2] == 100_000_000


def test_central_ray_mount_offset_and_body_flip_are_applied_before_pose():
    pose = (np.array([1., 2., 3.]), Rotation.from_euler('z', 90, degrees=True), 0)
    mount = np.array([.25, 0., -.18])
    ray = np.array([2., 1., 0.])
    assert place_center(ray, pose, mount, np.eye(3)) == pytest.approx((2., 4.25, 3.18))


def test_distinct_pass_support_does_not_repeat_count_a_turnaround():
    counter = SweepCounter()
    angles = [0., .9, 1.8, 1.8, .9, 0., .9]
    assert [counter.bearing(math.radians(a)) for a in angles] == [0, 0, 0, 0, 1, 1, 2]
    sweep_ids = np.array([0, 0, 1, 1, 2])
    xyz = np.array([[0., 0., 0.], [.04, .02, 0.], [.02, .02, 1.], [4., 5., 0.], [.04, .04, 0.]])
    ticks = np.array([1_100_000_000, 1_200_000_000, 1_300_000_000, 2_900_000_000, 3_000_000_000])
    assert repeat_support(xyz, ticks, sweep_ids).tolist() == [2, 2, 2, 1, 3]
