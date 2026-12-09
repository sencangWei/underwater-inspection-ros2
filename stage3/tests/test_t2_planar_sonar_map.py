"""Guard source-time pose placement and independent sonar correspondence."""

import math

import numpy as np
import pytest

from stage3.t2_planar_sonar_map import AnchorTimeline, Pose, mutual_matches, repeat_evidence


MS = 1_000_000


def sample(ms, *, segment=1, xy=(0., 0.), yaw=0.):
    return Pose(stamp=ms * MS, segment=segment, xy=xy, yaw=yaw, covariance=np.eye(3))


def test_exact_admitted_source_time_and_no_extrapolation():
    first = sample(100, xy=(1., -2.), yaw=.25)
    timeline = AnchorTimeline([first, sample(230)], ())
    actual, _ = timeline.at(first.stamp)
    assert actual is not None
    assert (actual.stamp, actual.segment) == (first.stamp, first.segment)
    assert actual.xy == pytest.approx(first.xy)
    assert actual.yaw == pytest.approx(first.yaw)
    assert timeline.at(first.stamp - 1)[0] is None
    assert timeline.at(230 * MS + 1)[0] is None


def test_full_source_gap_limit_and_shortest_wrapped_yaw():
    first = sample(100, xy=(0., -2.), yaw=math.radians(179.))
    last = sample(240, xy=(2., 2.), yaw=math.radians(-179.))
    at_limit = AnchorTimeline([first, last], ())
    actual, _ = at_limit.at(170 * MS)
    assert actual is not None
    assert actual.stamp == 170 * MS
    assert actual.segment == first.segment
    assert actual.xy == pytest.approx((1., 0.))
    assert abs(math.remainder(actual.yaw, 2. * math.pi)) == pytest.approx(math.pi)
    over_limit = AnchorTimeline([first, sample(241)], ())
    assert over_limit.at(170 * MS)[0] is None


def test_pose_bracket_does_not_cross_different_validity_segments():
    timeline = AnchorTimeline([sample(100), sample(200, segment=2)], ())
    assert timeline.at(150 * MS)[0] is None
    assert timeline.at(200 * MS)[0] is not None


def test_invalid_clock_interval_blocks_even_an_exact_sample():
    timeline = AnchorTimeline([sample(100), sample(170), sample(200)], ((150 * MS, 180 * MS),))
    assert timeline.at(170 * MS)[0] is None


def test_interpolation_bracket_cannot_bridge_an_invalid_interval():
    timeline = AnchorTimeline([sample(100), sample(200)], ((150 * MS, 180 * MS),))
    # Query itself is outside the hole, but both endpoints would influence it.
    assert timeline.at(140 * MS)[0] is None


def test_unterminated_invalid_tail_does_not_admit_a_late_anchor():
    timeline = AnchorTimeline([sample(100), sample(170)], ((150 * MS, None),))
    assert timeline.at(100 * MS)[0] is not None
    assert timeline.at(170 * MS)[0] is None


def test_matching_is_reciprocal_and_surface_normal_sign_does_not_matter():
    a = np.array([[0., 0.], [.1, 0.], [3., 0.]])
    b = np.array([[.03, 0.], [3.02, 0.]])
    ia, ib, distance = mutual_matches(a, np.tile([1., 0.], (3, 1)), b,
                                      np.array([[1., 0.], [-1., 0.]]), .15)
    assert dict(zip(zip(ia, ib), distance)) == pytest.approx({(0, 0): .03, (2, 1): .02})


@pytest.mark.parametrize(('separation', 'normal_dot', 'accepted'), [
    (.25, .71, True),
    (.251, .71, False),
    (.25, .69, False),
])
def test_matching_requires_both_horizontal_distance_and_surface_agreement(separation, normal_dot, accepted):
    ia, ib, distance = mutual_matches(np.array([[0., 0.]]), np.array([[1., 0.]]),
                                      np.array([[separation, 0.]]),
                                      np.array([[normal_dot, math.sqrt(1. - normal_dot**2)]]), .25)
    assert len(ia) == len(ib) == len(distance) == int(accepted)


@pytest.mark.parametrize('empty_side', ['first', 'second'])
def test_no_match_is_fabricated_when_one_packet_has_no_points(empty_side):
    point = np.array([[0., 0.]])
    normal = np.array([[1., 0.]])
    none = np.empty((0, 2))
    a, b = ((none, none), (point, normal)) if empty_side == 'first' else ((point, normal), (none, none))
    assert all(result.size == 0 for result in mutual_matches(*a, *b, .15))


def packet(group, segment, coords, *, held=True):
    n = len(coords)
    return ({'group': group, 'segment': segment}, np.array(coords, dtype=float),
            np.tile([1., 0.], (n, 1)), np.full(n, held, dtype=bool), np.full(n, .03))


def test_duplicates_inside_one_packet_do_not_add_independent_support():
    a = packet(0, 1, [[0., 0.], [.01, 0.]])
    repeat, held_repeat, checks = repeat_evidence([a], .15)
    assert [np.asarray(row).tolist() for row in repeat] == [[1, 1]]
    assert [np.asarray(row).tolist() for row in held_repeat] == [[0, 0]]
    assert not checks


def test_cross_segment_matches_are_logged_but_do_not_add_repeat_support():
    a = packet(0, 1, [[0., 0.], [.08, 0.]])
    b = packet(1, 1, [[.01, 0.]])
    c = packet(2, 2, [[.02, 0.]])
    repeat, held_repeat, checks = repeat_evidence([a, b, c], .15)
    assert [np.asarray(row).tolist() for row in repeat] == [[2, 1], [2], [1]]
    assert [np.asarray(row).tolist() for row in held_repeat] == [[1, 0], [1], [0]]
    assert len(checks) == 3
    cross_segment = [r for r in checks if not r['same_routing_segment']]
    assert [r['reciprocal_matches'] for r in cross_segment] == [1, 1]


def test_fit_used_bins_can_repeat_but_are_not_heldout_confirmation():
    a = packet(0, 1, [[0., 0.]], held=False)
    b = packet(1, 1, [[.01, 0.]], held=False)
    repeat, held_repeat, checks = repeat_evidence([a, b], .15)
    assert [np.asarray(row).tolist() for row in repeat] == [[2], [2]]
    assert [np.asarray(row).tolist() for row in held_repeat] == [[0], [0]]
    assert checks[0]['matches_with_fit_heldout_bins'] == 0
