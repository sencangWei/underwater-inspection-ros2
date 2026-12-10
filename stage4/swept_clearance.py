"""Directional clearance on a fixed-depth three-state map, without changing it."""

from dataclasses import dataclass
from itertools import islice
import math

import numpy as np
from scipy.spatial import ConvexHull, QhullError

from volume_planner import FREE, OCCUPIED, UNKNOWN


# B0 horizontal equipment envelope: 0.235 m north, 0.2875 m east from base.
# Add the existing 0.15 m margin and at least 0.035 m positional allowance.
B0_HALF_AXES_M = (.420, .475)
MAX_YAW_STEP_RAD = .12
MAX_CHECKPOINTS = 64
MAX_PIECES = 128
MAX_CANDIDATE_CELLS = 160_000
MAX_LOCAL_SPAN_M = 4.
EPS = 1e-10
_SIGNS = np.array(((-1., -1.), (1., -1.), (1., 1.), (-1., 1.)))


@dataclass(frozen=True)
class SweepCellDetails:
    """Exact classified [north,east] indices of the query's input grid."""
    occupied: tuple[tuple[int,int], ...]
    new_unknown: tuple[tuple[int,int], ...]
    initial_only_unknown: tuple[tuple[int,int], ...]


@dataclass(frozen=True)
class SweepResult:
    allowed: bool
    reason: str
    occupied_cells: int = 0
    new_unknown_cells: int = 0
    initial_only_unknown_cells: int = 0
    outside_grid: bool = False
    cells: SweepCellDetails | None = None


def _rotation(angle):
    c, s = math.cos(angle), math.sin(angle)
    return np.array(((c, -s), (s, c)))


def _clip_axis(polygon, axis, boundary, sign):
    """Clip a convex XY polygon against an inclusive axis-aligned half-plane."""
    if not polygon:
        return []
    result = []
    a = polygon[-1]
    da = sign*(a[axis]-boundary)
    for b in polygon:
        db = sign*(b[axis]-boundary)
        if (da >= 0.) != (db >= 0.):
            u = da/(da-db)
            result.append(tuple(a[i]+u*(b[i]-a[i]) for i in (0, 1)))
        if db >= 0.:
            result.append(b)
        a, da = b, db
    return result


def _initial_only(hull, cell_lo, step, initial_rotation, half_axes):
    polygon = hull.tolist()
    for i in (0, 1):
        polygon = _clip_axis(polygon, i, cell_lo[i], 1.)
        polygon = _clip_axis(polygon, i, cell_lo[i]+step, -1.)
        if not polygon:
            # SAT includes a tolerance. If clipping can't confirm such an
            # ambiguous intersection, fail closed, not as initial-only.
            return False
    body_coordinates = np.asarray(polygon)@initial_rotation
    return bool(np.all(abs(body_coordinates) <= half_axes+EPS))


class SweptClearance:
    """Check linear NE/yaw segments, including the caller's braking extension.

    Pose checkpoints use map-grid NED coordinates. Only the actual first
    footprint is exempt from the unknown rule, not later checkpoint footprints.
    Occupied and out-of-map parts of the conservative sweep always block.
    This geometric predicate does not estimate stopping time or pose error.
    """

    def __init__(self, volume, cells, *, half_axes=B0_HALF_AXES_M):
        cells, half_axes = np.asarray(cells), np.asarray(half_axes, dtype=float)
        if (cells.shape != volume.voxels.shape[:2] or not np.isin(cells,(FREE,OCCUPIED,UNKNOWN)).all()
                or half_axes.shape != (2,) or not np.isfinite(half_axes).all() or np.any(half_axes <= 0.)):
            raise ValueError('expected a native slab and two positive footprint half-axes')
        self.cells = np.array(cells, dtype=np.int8, copy=True)
        self.cells.setflags(write=False)
        self.origin = np.asarray(volume.origin[:2], dtype=float).copy()
        self.step = float(volume.step)
        self.shape = np.asarray(cells.shape)
        self.half_axes = half_axes.copy()
        self.radius = float(np.linalg.norm(half_axes))

    def _enclosing_pieces(self, points, ya, convex_envelope):
        corners = _SIGNS*self.half_axes
        if convex_envelope:
            angles = [math.remainder(math.remainder(yaw,math.tau)-ya,math.tau) for yaw in points[:,2]]
            if any(abs(angle)>EPS for angle in angles):
                raise ValueError('convex translational envelope requires constant yaw')
            centers = np.vstack((np.zeros(2),points[:,:2]))
            yield (centers[:,None,:]+(corners@_rotation(ya).T)[None,:,:]).reshape(-1,2)
            return
        pieces = 0
        a = np.zeros(2)
        for n,e,yaw in points:
            b = np.array((n,e))
            dy = math.remainder(math.remainder(yaw,math.tau)-ya,math.tau)
            count = max(1,math.ceil(abs(dy)/MAX_YAW_STEP_RAD))
            pieces += count
            if pieces > MAX_PIECES:
                raise ValueError('yaw sweep subdivision bound exceeded')
            # A material corner's yaw arc deviates from its linear endpoint
            # interpolant by at most ||corner|| * angle**2 / 8. Translation
            # is already linear. Expand the convex hull by a containing box.
            pad = self.radius*(dy/count)**2/8.
            offsets = _SIGNS*pad
            for i in range(count):
                u,v = i/count,(i+1)/count
                foot_a = a+u*(b-a)+corners@_rotation(ya+u*dy).T
                foot_b = a+v*(b-a)+corners@_rotation(ya+v*dy).T
                endpoints = np.vstack((foot_a,foot_b))
                yield (endpoints[:,None,:]+offsets[None,:,:]).reshape(-1,2) if pad else endpoints
            a,ya = b,math.remainder(ya+dy,math.tau)

    def check(self, start_ne, start_yaw, poses, *, convex_envelope=False, details=False):
        """Check a waypoint sweep or a constant-yaw hull of translation extrema."""
        try:
            first = np.asarray((*start_ne,start_yaw), dtype=float)
            points = np.asarray(list(islice(poses,MAX_CHECKPOINTS+1)), dtype=float)
        except (TypeError, ValueError, OverflowError):
            return SweepResult(False,'invalid_motion')
        if (first.shape != (3,) or points.ndim != 2 or points.shape[1] != 3
                or not 0 < len(points) <= MAX_CHECKPOINTS
                or not np.isfinite(first).all() or not np.isfinite(points).all()
                or type(convex_envelope) is not bool or type(details) is not bool):
            return SweepResult(False,'invalid_motion')

        # Do geometric arithmetic in metres relative to the first pose.
        # Candidate index windows remain in the original lattice.
        origin = self.origin-first[:2]
        points[:,:2] -= first[:2]
        if (not np.isfinite(origin).all() or not np.isfinite(points).all()
                or np.any(abs(points[:,:2])>MAX_LOCAL_SPAN_M)):
            return SweepResult(False,'invalid_motion')
        end_grid = origin+self.step*self.shape
        occupied, unknown, initial_only = set(), set(), set()
        checked_cells = 0
        outside = False
        yaw = math.remainder(first[2],math.tau)
        initial_rotation = _rotation(yaw)
        cell_body_radius = .5*self.step*abs(initial_rotation).sum(axis=0)
        try:
            enclosing_pieces = tuple(self._enclosing_pieces(points,yaw,convex_envelope))
        except ValueError:
            return SweepResult(False,'invalid_motion')
        for enclosing in enclosing_pieces:
            try:
                hull = enclosing[ConvexHull(enclosing).vertices]
            except QhullError:
                return SweepResult(False,'invalid_motion')
            lo,hi = hull.min(axis=0),hull.max(axis=0)
            if np.any(lo<=origin+EPS) or np.any(hi>=end_grid-EPS):
                outside = True
            # Include any cell touching the hull's bounding box, even at
            # an exact grid line. Clamp *before* converting to integers.
            i0 = np.floor(np.clip((lo-origin-EPS)/self.step,0,self.shape)).astype(int)
            i1 = np.floor(np.clip((hi-origin+EPS)/self.step,-1,self.shape-1)).astype(int)+1
            if np.any(i1<=i0):
                continue
            view = self.cells[i0[0]:i1[0],i0[1]:i1[1]]
            checked_cells += view.size
            if checked_cells > MAX_CANDIDATE_CELLS:
                return SweepResult(False,'invalid_motion')
            indexes = np.argwhere(view!=FREE)+i0
            if not len(indexes):
                continue
            centers = origin+self.step*(indexes+.5)
            tangents = np.roll(hull,-1,axis=0)-hull
            normals = np.column_stack((tangents[:,1],-tangents[:,0]))
            normals /= np.linalg.norm(normals,axis=1)[:,None]
            # The AABB already checked the other two SAT axes.
            limits = np.einsum('ij,ij->i',normals,hull)
            square_radius = .5*self.step*abs(normals).sum(axis=1)
            overlap = np.all(centers@normals.T <= limits+square_radius+EPS,axis=1)
            body_center = abs(centers[overlap]@initial_rotation)
            # Most ambiguous cells are either already entirely within the
            # first footprint or have a separating body axis. Clip only the
            # strip of cells that straddle its boundary.
            wholly_initial = np.all(body_center+cell_body_radius<=self.half_axes+EPS,axis=1)
            clear_of_initial = np.any(body_center-cell_body_radius>self.half_axes+EPS,axis=1)
            for index,inside,separate in zip(indexes[overlap],wholly_initial,clear_of_initial):
                key = tuple(index)
                if self.cells[key]==OCCUPIED:
                    occupied.add(key)
                elif key not in unknown:
                    if inside or (not separate and _initial_only(
                            hull,origin+self.step*index,self.step,initial_rotation,self.half_axes)):
                        initial_only.add(key)
                    else:
                        unknown.add(key)
                        initial_only.discard(key)

        reason = ('occupied' if occupied else 'outside_grid' if outside else
                  'unknown_new' if unknown else 'clear')
        exact = None
        if details:
            # Convert NumPy indices and sort only for read-only audits.
            indices = lambda keys: tuple((int(i),int(j)) for i,j in sorted(keys))
            exact = SweepCellDetails(indices(occupied),indices(unknown),indices(initial_only))
        return SweepResult(reason=='clear',reason,len(occupied),len(unknown),len(initial_only),outside,exact)
