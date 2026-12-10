"""Pure initial admission of a live map route; does not issue control.

The caller binds the map key to an observed octree and its verified map/odom
alignment, passes the latest matched Stage 2 pair, and supplies a certificate
check over that exact snapshot in controller local NED. The caller must still
check the wall clock and revalidate motion while following.
"""

from collections.abc import Callable, Mapping
from dataclasses import dataclass
from math import dist, isfinite
from numbers import Real
import os


POINT = tuple[float, float, float]
LOCAL_FRAMES = ('local_ned', 'bluerov2/base_link')
MAX_POSE_AGE_NS = 250_000_000


def selected_demo_feedback():
    """The tagged B1 fixture is a separate opt-in, never a truth fallback."""
    return 'fusion' if os.environ.get('STAGE3_B1_FIDUCIAL_AID') == '1' else 'svin2'


@dataclass(frozen=True)
class MapKey:
    source_ns: int
    frame_id: str
    clock_map_id: str
    revision: str  # Changes with the native map payload OR its accepted alignment.


@dataclass(frozen=True)
class LivePose:
    source_ns: int
    frames: tuple[str, str]
    position_ned_m: POINT
    status: Mapping


@dataclass(frozen=True)
class RouteRequest:
    map_key: MapKey
    pose_source_ns: int
    start_ned_m: POINT


@dataclass(frozen=True)
class Handoff:
    reason: str
    path_ned_m: tuple[POINT, ...] = ()


def _fresh(now_ns, stamp_ns, age_ns):
    return (type(now_ns) is int and type(stamp_ns) is int and type(age_ns) is int
            and stamp_ns > 0 and 0 <= now_ns - stamp_ns <= age_ns)


def _point(value):
    try:
        axes = tuple(value)
    except TypeError:
        return None
    if len(axes) != 3 or any(not isinstance(x, Real) or isinstance(x, bool) or not isfinite(x) for x in axes):
        return None
    return tuple(map(float, axes))


def live_input_rejection(now_ns, map_key, pose, max_map_age_ns):
    if (map_key is None or map_key.frame_id != 'stage3_map'
            or not isinstance(map_key.revision, str) or not map_key.revision
            or not isinstance(map_key.clock_map_id, str) or not map_key.clock_map_id
            or not _fresh(now_ns, map_key.source_ns, max_map_age_ns)):
        return 'map_missing_stale_or_unbound'
    if pose is None or not _fresh(now_ns, pose.source_ns, MAX_POSE_AGE_NS):
        return 'pose_missing_or_stale'
    if pose.status.get('clock_map_id') != map_key.clock_map_id:
        return 'map_pose_epoch_mismatch'
    s = pose.status
    if not (pose.frames == LOCAL_FRAMES and (s.get('frame_id'),s.get('child_frame_id')) == LOCAL_FRAMES
            and s.get('feedback_source') == selected_demo_feedback() and s.get('truth_comparison') is False
            and s.get('time_status') == 'valid' and s.get('full_state_valid') is True
            and s.get('horizontal_valid') is True and s.get('reason') == 'selected_source_admitted'
            and s.get('source_ns') == s.get('sample_time_session_ns') == pose.source_ns
            and map_key.source_ns <= pose.source_ns and _point(pose.position_ned_m) is not None):
        return 'pose_not_exact_admitted_state'
    return None


def request_from_live_pose(now_ns, map_key, pose, *, max_map_age_ns):
    """Freeze the actual admitted start, never a scenario benchmark endpoint."""
    if live_input_rejection(now_ns, map_key, pose, max_map_age_ns) is not None:
        return None
    return RouteRequest(map_key,pose.source_ns,_point(pose.position_ned_m))


def admit_route(now_ns, request, path, latest_map, latest_pose, *,
                max_map_age_ns, max_join_m, edge_free: Callable[[POINT, POINT], bool]):
    """Return an empty STOP result unless the current snapshot authorizes every edge."""
    if request is None or not path:
        return Handoff('no_route')
    if (reason := live_input_rejection(now_ns,latest_map,latest_pose,max_map_age_ns)) is not None:
        return Handoff(reason)
    if request.map_key != latest_map or request.pose_source_ns > latest_pose.source_ns:
        return Handoff('request_superseded')
    points = tuple(_point(p) for p in path)
    if len(points) < 2 or any(p is None for p in points):
        return Handoff('malformed_path')
    if points[0] != request.start_ned_m:
        return Handoff('wrong_request_start')
    if any(a == b for a,b in zip(points,points[1:])):
        return Handoff('malformed_path')
    current = _point(latest_pose.position_ned_m)
    if not isfinite(max_join_m) or max_join_m < 0 or dist(current,points[0]) > max_join_m:
        return Handoff('current_pose_too_far_from_start')
    if current != points[0]:
        points = (current,*points)
    try:
        if not all(edge_free(a,b) for a,b in zip(points,points[1:])):
            return Handoff('uncertified_segment')
    except (TypeError, ValueError, RuntimeError):
        return Handoff('certificate_unavailable')
    return Handoff('admitted',points)
