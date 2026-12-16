"""Idealized, geometry-only Omniscan-like profiles for an offline map comparison.

One ping has a wide elevation fan and a narrow azimuth footprint. There is no
multipath, speckle, sidelobe, detection probability, or vendor beamforming.
Coordinates use NED in the world and forward/right/down in the robot body.
"""
import numpy as np


def _first_cylinder_hit(origin, rays, center_xy, radius, min_z, max_z):
    """First nonnegative range to a closed, vertical, finite cylinder."""
    dx = origin[:2] - np.asarray(center_xy, dtype=float)
    horizontal = rays[:, :2]
    a = np.einsum('ij,ij->i', horizontal, horizontal)
    b = horizontal @ dx
    c = dx @ dx - radius**2
    discriminant = b*b - a*c
    roots = np.sqrt(np.maximum(discriminant, 0.))
    hits = np.full(len(rays), np.inf)
    dz = rays[:, 2]
    for numerator in (-b-roots, -b+roots):
        ranges = np.divide(numerator, a, out=np.zeros_like(a), where=a > 1e-12)
        depth = origin[2] + ranges*dz
        valid = ((a > 1e-12) & (discriminant >= 0.) & (ranges >= 0.) &
                 (depth >= min_z) & (depth <= max_z))
        hits = np.minimum(hits, np.where(valid, ranges, np.inf))
    for depth in (min_z, max_z):
        ranges = np.divide(depth-origin[2], dz, out=np.zeros_like(dz),
                           where=abs(dz) > 1e-12)
        offsets = dx + ranges[:, None]*horizontal
        valid = ((abs(dz) > 1e-12) & (ranges >= 0.) &
                 (np.einsum('ij,ij->i', offsets, offsets) <= radius**2))
        hits = np.minimum(hits, np.where(valid, ranges, np.inf))
    return hits


def cast_profile(position_ned, body_to_ned, cylinders, *,
                 sounder_origin_body=(0., 0., 0.), yaw_deg=90., down_deg=30.,
                 fan_deg=90., along_deg=.8, max_range_m=6., min_range_m=.3):
    """Return modeled body-frame returns, including the mounting translation.

    Cast three deterministic rays across the azimuth thickness for each
    roughly one-degree elevation sample. Keep the nearest surface hit, then
    report its range and elevation at the center azimuth: no resolved bearing
    within the thin beam is assumed. A hit inside the minimum range occludes
    farther hits but yields no reported sample. No-hit rays produce no points
    and should not be used to infer free space.
    """
    position = np.asarray(position_ned, dtype=float)
    rotation = np.asarray(body_to_ned, dtype=float)
    mount = np.asarray(sounder_origin_body, dtype=float)
    if position.shape != (3,) or mount.shape != (3,) or rotation.shape != (3, 3):
        raise ValueError('expected a position, mounting offset, and 3x3 body rotation')
    if not (0. < fan_deg <= 180. and 0. <= along_deg < 180. and
            0. <= min_range_m < max_range_m):
        raise ValueError('invalid fan geometry or range limits')
    count = int(np.ceil(fan_deg))+1
    elevation = np.deg2rad(down_deg + np.linspace(-fan_deg/2, fan_deg/2, count))
    yaw = np.deg2rad(yaw_deg + np.array([-along_deg/2, 0., along_deg/2]))
    rays_body = np.stack((
        np.cos(elevation)[:, None]*np.cos(yaw),
        np.cos(elevation)[:, None]*np.sin(yaw),
        np.broadcast_to(np.sin(elevation)[:, None], (count, len(yaw))),
    ), axis=-1)
    origin = position + rotation @ mount
    rays_ned = rays_body.reshape(-1, 3) @ rotation.T
    ranges = np.full(len(rays_ned), np.inf)
    for center_xy, radius, min_z, max_z in cylinders:
        ranges = np.minimum(ranges, _first_cylinder_hit(
            origin, rays_ned, center_xy, radius, min_z, max_z))
    nearest = ranges.reshape(count, len(yaw)).min(axis=1)
    valid = (nearest >= min_range_m) & (nearest <= max_range_m)
    return mount + nearest[valid, None]*rays_body[valid, 1]
