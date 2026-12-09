"""Pure frame adapter for native/guarded acoustic feedback, not a control gate.

The input is SVIn2's `world/world` pose and twist: W is Z-up and the body
is FRD. The default keeps the acoustic startup seed's forward basis. The
formal visual route aligns horizontal +X to the first admitted body's
projected forward direction, since the native visual world's yaw is a gauge.
The output is a local NED-oriented pose, not geographic north/east. Its
horizontal origin is the first admitted native pose. Only the initial
absolute down coordinate is anchored to source-stamped pressure from the
existing Stonefish gauge model. No truth, ROS subscription, covariance
claim, or horizontal-control admission is supplied by this adapter.
"""

from dataclasses import dataclass
from math import atan2, isfinite, pi
from numbers import Integral

import numpy as np
from scipy.spatial.transform import Rotation


SOURCE_FRAME = "world"
SOURCE_TWIST_FRAME = "world"
LOCAL_FRAME = "local_ned"
BODY_FRAME = "bluerov2/base_link"
MAX_ODOM_AGE_NS = 250_000_000
MAX_INITIAL_PRESSURE_AGE_NS = 120_000_000

# Proper (det=+1) parent-frame rotation: seed-forward/left/up -> forward/right/down.
_LOCAL_FROM_WORLD = Rotation.from_matrix(np.diag([1., -1., -1.]))


def _tick(value, field):
    if not isinstance(value, Integral) or isinstance(value, bool) or value <= 0:
        raise ValueError(f"{field} must be a positive source tick in nanoseconds")
    return int(value)


def _vector(values, size, field):
    vector = np.asarray(values, dtype=float)
    if vector.shape != (size,) or not np.isfinite(vector).all():
        raise ValueError(f"{field} must contain {size} finite components")
    return vector


def _wrap(angle):
    return (angle + pi) % (2 * pi) - pi


@dataclass(frozen=True)
class WorldOdom:
    stamp_ns: int
    position: tuple[float, float, float]
    orientation_xyzw: tuple[float, float, float, float]
    linear_world: tuple[float, float, float]
    angular_world: tuple[float, float, float]
    frame_id: str = SOURCE_FRAME
    child_frame_id: str = SOURCE_TWIST_FRAME


@dataclass(frozen=True)
class GaugePressure:
    stamp_ns: int
    receipt_ns: int
    pressure_pa: float


@dataclass(frozen=True)
class LocalNedOdom:
    stamp_ns: int
    position: tuple[float, float, float]
    orientation_xyzw: tuple[float, float, float, float]
    linear_body: tuple[float, float, float]
    angular_body: tuple[float, float, float]
    yaw_rad: float
    frame_id: str = LOCAL_FRAME
    child_frame_id: str = BODY_FRAME


def _checked_odom(odom, now, max_age):
    stamp = _tick(odom.stamp_ns, "odometry acquisition")
    now = _tick(now, "current clock")
    if not 0 <= now - stamp <= max_age:
        raise ValueError("odometry acquisition is stale or in the future")
    if (odom.frame_id, odom.child_frame_id) != (SOURCE_FRAME, SOURCE_TWIST_FRAME):
        raise ValueError("expected a native world/world pose and world-expressed twist")
    position = _vector(odom.position, 3, "position")
    q = _vector(odom.orientation_xyzw, 4, "quaternion")
    if abs(np.linalg.norm(q) - 1) > 1e-3:
        raise ValueError("odometry quaternion must be unit length")
    rotation = Rotation.from_quat(q)
    if np.linalg.norm(rotation.apply([1., 0., 0.])[:2]) < 1e-8:
        raise ValueError("local yaw is undefined when body forward is vertical")
    linear = _vector(odom.linear_world, 3, "linear world twist")
    angular = _vector(odom.angular_world, 3, "angular world twist")
    return stamp, position, rotation, linear, angular


@dataclass(frozen=True)
class LocalNedFeedback:
    """Immutable mapping. Caller admits only strictly advancing samples.

    Pass original ROS sensor/state acquisition stamps and the observed
    simulation source clock, not wall time or freshly restamped values.
    Pass the newest pressure acquired no later than the first state that
    has already arrived. Pressure is not reused to reset later depth.
    """

    origin_stamp_ns: int
    origin_world: tuple[float, float, float]
    origin_depth_m: float
    pressure_stamp_ns: int
    odom_max_age_ns: int = MAX_ODOM_AGE_NS
    heading_offset_rad: float = 0.

    @property
    def local_from_world(self):
        return Rotation.from_rotvec([0.,0.,self.heading_offset_rad]) * _LOCAL_FROM_WORLD

    @classmethod
    def anchor(
        cls, first: WorldOdom, pressure: GaugePressure, now_ns: int, *,
        density_kg_m3: float = 1031., gravity_m_s2: float = 9.81,
        pressure_max_age_ns: int = MAX_INITIAL_PRESSURE_AGE_NS,
        odom_max_age_ns: int = MAX_ODOM_AGE_NS,
        align_heading: bool = False,
    ) -> "LocalNedFeedback":
        max_pressure = _tick(pressure_max_age_ns, "pressure maximum age")
        max_odom = _tick(odom_max_age_ns, "odometry maximum age")
        stamp, position, world_from_body, _, _ = _checked_odom(first, now_ns, max_odom)
        acquired = _tick(pressure.stamp_ns, "pressure acquisition")
        received = _tick(pressure.receipt_ns, "pressure receipt")
        if not acquired <= received <= now_ns or not 0 <= stamp - acquired <= max_pressure:
            raise ValueError("initial pressure is stale, noncausal, or not yet received")
        if not all(isfinite(x) and x > 0 for x in (pressure.pressure_pa, density_kg_m3, gravity_m_s2)):
            raise ValueError("expected finite positive Stonefish gauge pressure, density, and gravity")
        scale = density_kg_m3 * gravity_m_s2
        if not isfinite(scale) or scale <= 0:
            raise ValueError("invalid gauge pressure conversion scale")
        depth = pressure.pressure_pa / scale
        if not isfinite(depth) or depth <= 0:
            raise ValueError("invalid initial gauge depth")
        forward = _LOCAL_FROM_WORLD.apply(world_from_body.apply([1.,0.,0.]))
        offset = -atan2(forward[1],forward[0]) if align_heading else 0.
        return cls(stamp, tuple(position), depth, acquired, max_odom, offset)

    def convert(self, sample: WorldOdom, now_ns: int) -> LocalNedOdom:
        stamp, position, world_from_body, linear, angular = _checked_odom(sample, now_ns, self.odom_max_age_ns)
        if stamp < self.origin_stamp_ns:
            raise ValueError("odometry predates the local NED anchor")
        local_from_world = self.local_from_world
        position_local = local_from_world.apply(position - self.origin_world)
        position_local[2] += self.origin_depth_m
        local_from_body = local_from_world * world_from_body
        forward_local = local_from_body.apply([1., 0., 0.])
        body_from_world = world_from_body.inv()
        return LocalNedOdom(
            stamp, tuple(position_local), tuple(local_from_body.as_quat()),
            tuple(body_from_world.apply(linear)), tuple(body_from_world.apply(angular)),
            _wrap(atan2(forward_local[1], forward_local[0])),
        )
