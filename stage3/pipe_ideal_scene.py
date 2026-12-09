"""First-hit optical depth from B0's frozen geometry, for diagnostics only.

Reproduces the pinned Stonefish 1.6 static visual geometry (not its Bullet
heightfield triangulation). Water, lighting, particles, and the observing
vehicle's own geometry are not modeled.
"""

from dataclasses import dataclass
from pathlib import Path
from xml.etree import ElementTree as ET

import cv2
import numpy as np
from scipy.spatial.transform import Rotation


EPS = 1e-9
BOX_PLANES = np.vstack((np.eye(3), -np.eye(3)))


def vector(raw):
    values = np.array(raw.split(), dtype=float)
    if values.shape != (3,) or not np.isfinite(values).all():
        raise ValueError('expected a finite 3-vector')
    return values


def pose(node):
    return vector(node.attrib['xyz']), Rotation.from_euler('xyz', vector(node.attrib['rpy']))


def clip(distances, rates):
    """Intersect ray parameters with all halfspaces rates*t <= distances."""
    parallel = abs(rates) <= EPS
    with np.errstate(divide='ignore', invalid='ignore'):
        ts = distances / rates
    entry = np.max(np.where(rates < -EPS, ts, -np.inf), axis=1)
    exit_ = np.min(np.where(rates > EPS, ts, np.inf), axis=1)
    valid = ~np.any(parallel & (distances < -EPS), axis=1)
    return entry, exit_, valid


def bounds_clip(origin, dirs, lo, hi, limit):
    """Compact three-axis slab intersection with the requested range."""
    entry = np.zeros(len(dirs))
    exit_ = np.broadcast_to(limit, entry.shape).copy()
    for p,d,a,b in zip(origin,dirs.T,lo,hi):
        moving = abs(d)>EPS
        with np.errstate(divide='ignore',invalid='ignore'):
            ta,tb = (a-p)/d,(b-p)/d
        entry = np.maximum(entry,np.where(moving,np.minimum(ta,tb),0.))
        exit_ = np.minimum(exit_,np.where(moving,np.maximum(ta,tb),
                                          np.inf if a-EPS<=p<=b+EPS else -np.inf))
    return entry,exit_,(entry<=exit_+EPS)&(exit_>EPS)


@dataclass
class Solid:
    name: str
    position: np.ndarray
    normals: np.ndarray
    offsets: np.ndarray
    extent: np.ndarray

    def intersections(self, origin, dirs, limit):
        # Reject disjoint rays before touching all (up to 48) cylinder planes.
        rel = origin-self.position
        _,_, candidate = bounds_clip(rel,dirs,-self.extent,self.extent,limit)
        result = np.full(len(dirs),np.inf)
        if not candidate.any():
            return result
        entry, exit_, valid = clip(self.offsets - self.normals @ rel, dirs[candidate] @ self.normals.T)
        hit = np.where(entry > EPS, entry, exit_)
        result[candidate] = np.where(valid & (entry <= exit_+EPS) & (hit > EPS)
                                     & (hit <= limit[candidate]+EPS),hit,np.inf)
        return result


def solid(name, kind, dimensions, position, rotation):
    if kind == 'box':
        extents = vector(dimensions.attrib['xyz']) / 2.
        normals, offsets = BOX_PLANES, np.tile(extents, 2)
    elif kind == 'cylinder':
        r, half = float(dimensions.attrib['radius']), float(dimensions.attrib['height']) / 2.
        if not np.isfinite((r, half)).all() or min(r, half) <= 0.:
            raise ValueError(f'invalid cylinder dimensions for {name}')
        slices = max(int(np.ceil(2. * np.pi * r / .1)), 32)
        step = 2. * np.pi / slices
        azimuth = step * (np.arange(slices) + .5)
        # BuildCylinder uses vertices (sin(phi), -cos(phi)) and corrects
        # its radius for volume. Each facet has the midpoint normal here.
        normals = np.vstack((np.c_[np.sin(azimuth), -np.cos(azimuth), np.zeros(slices)],
                             ((0., 0., 1.), (0., 0., -1.))))
        radius = r * np.sqrt(step / np.sin(step))
        inradius = radius * np.cos(step / 2.)
        offsets = np.r_[np.full(slices, inradius), half, half]
        extents = np.array((radius,radius,half))
    else:
        raise ValueError(f'unsupported frozen scene primitive {kind}')
    if np.any(offsets <= 0.):
        raise ValueError(f'invalid solid dimensions for {name}')
    return Solid(name, position, rotation.apply(normals), offsets, abs(rotation.as_matrix()) @ extents)


@dataclass
class Terrain:
    name: str
    position: np.ndarray
    inverse_rotation: Rotation
    xy_step: np.ndarray
    z: np.ndarray

    def intersections(self, origin, dirs, limit):
        """Exact piecewise-planar intersections using 2D cell traversal."""
        origin = self.inverse_rotation.apply(origin-self.position)
        dirs = self.inverse_rotation.apply(dirs)
        ny, nx = self.z.shape
        origin[:2] = origin[:2] / self.xy_step + (np.array((nx, ny))-1.) / 2.
        dirs[:, :2] /= self.xy_step
        lo = np.array((0., 0., self.z.min()))
        hi = np.array((nx-1., ny-1., self.z.max()))
        # Limit traversal first to the heightfield's thin bounding slab.
        entry, exit_, valid = bounds_clip(origin,dirs,lo,hi,limit)
        ids = np.flatnonzero(valid)
        hits = np.full(len(dirs), np.inf)
        if not len(ids):
            return hits
        d = dirs[ids]
        t0, t1 = entry[ids], exit_[ids]
        step = np.sign(d[:, :2]).astype(int)
        start = origin[:2] + t0[:, None] * d[:, :2]
        ij = np.floor(start + EPS * step).astype(int)
        ij = np.clip(ij, (0, 0), (nx-2, ny-2))
        for _ in range(nx+ny):
            if not len(ids):
                break
            i,j = ij.T
            with np.errstate(divide='ignore', invalid='ignore'):
                crossing = np.where(step != 0, (ij+(step>0)-origin[:2])/d[:,:2], np.inf)
            t_end = np.minimum(t1, crossing.min(axis=1))
            za, zb = self.z[j,i], self.z[j,i+1]
            zc, zd = self.z[j+1,i], self.z[j+1,i+1]
            cell_origin = origin[:2] - ij
            found = np.full(len(ids), np.inf)
            # Diagonal joins (i+1,j) to (i,j+1), exactly as BuildTerrain.
            for upper, height, zx, zy in ((False, za, zb-za, zc-za),
                                           (True, zb+zc-zd, zd-zc, zd-zb)):
                rate = d[:,2]-zx*d[:,0]-zy*d[:,1]
                with np.errstate(divide='ignore', invalid='ignore'):
                    t = (height + zx*cell_origin[:,0]+zy*cell_origin[:,1]-origin[2]) / rate
                    xy_sum = cell_origin.sum(axis=1)+t*(d[:,0]+d[:,1])
                in_triangle = (xy_sum >= 1.-EPS) if upper else (xy_sum <= 1.+EPS)
                hit = (abs(rate)>EPS) & (t>EPS) & (t>=t0-EPS) & (t<=t_end+EPS) & (t<=t1+EPS) & in_triangle
                found = np.minimum(found, np.where(hit,t,np.inf))
            hits[ids] = np.minimum(hits[ids],found)
            i_next = crossing <= t_end[:,None]+EPS
            ij_next = ij + step*i_next
            active = (~np.isfinite(found) & (t_end < t1-EPS) & np.any(i_next,axis=1)
                      & np.all(ij_next >= (0,0),axis=1) & np.all(ij_next < (nx-1,ny-1),axis=1))
            ids, d, step = ids[active], d[active], step[active]
            ij, t0, t1 = ij_next[active], t_end[active], t1[active]
        return hits


@dataclass
class Scene:
    surfaces: tuple

    @property
    def surface_names(self):
        return tuple(surface.name for surface in self.surfaces)

    def first_hits(self, origin_world_ned, directions_world_ned, max_depth_m):
        """Return optical ray scale t, not Euclidean distance. Misses stay inf."""
        origin = np.asarray(origin_world_ned, dtype=float)
        dirs = np.asarray(directions_world_ned, dtype=float)
        if (origin.shape != (3,) or dirs.ndim != 2 or dirs.shape[1] != 3
                or not np.isfinite(origin).all() or not np.isfinite(dirs).all()
                or not np.isfinite(max_depth_m) or max_depth_m <= 0.):
            raise ValueError('expected finite NED origin/directions and positive optical limit')
        hits = np.full(len(dirs), np.inf)
        for surface in self.surfaces:
            hits = np.minimum(hits, surface.intersections(origin, dirs, np.minimum(hits, max_depth_m)))
        return hits


def load_scene(world: Path):
    """Only explicitly modeled archived B0 world geometry may be ray-traced."""
    world = Path(world)
    root = ET.parse(world).getroot()
    visual_only = 'data/worlds/common/visual.scn'
    if any(node.find("arg[@name='vehicle_name'][@value='bluerov2']") is None
           and node.get('file') != visual_only for node in root.findall('include')):
        raise ValueError('unexpected scene include outside the observing BlueROV2')
    surfaces = []
    for node in root.findall('static'):
        kind, name = node.attrib['type'], node.attrib['name']
        position, rotation = pose(node.find('world_transform'))
        dims = node.find('dimensions')
        if kind != 'terrain':
            surfaces.append(solid(name, kind, dims, position, rotation))
            continue
        path = Path(node.find('height_map').attrib['filename'])
        if not path.is_absolute():
            path = world.parent / path
        image = cv2.imread(str(path), cv2.IMREAD_UNCHANGED)
        height = float(dims.attrib['height'])
        xy_step = np.array([float(dims.attrib[attr]) for attr in ('scalex','scaley')])
        if (image is None or image.dtype != np.uint16 or image.ndim != 2 or min(image.shape)<2
                or not np.isfinite(np.r_[height,xy_step]).all() or min(height,*xy_step)<=0.):
            raise ValueError('expected the frozen uint16 heightfield with positive scale')
        elevations = (1.-image.astype(float)/65535.)*height
        # BuildTerrain subtracts maxHeight/2 from mesh Z. AddToSimulation
        # supplies the other half through the terrain motion state.
        surfaces.append(Terrain(name, position, rotation.inv(), xy_step, elevations-elevations.max()))
    for node in root.findall('animated'):
        keys = [pose(key) for key in node.findall('trajectory/keypoint')]
        local, local_rot = pose(node.find('origin'))
        if (not keys or any(not np.array_equal(keys[0][0],p) or (keys[0][1].inv()*r).magnitude() > EPS
                            for p,r in keys[1:]) or (local_rot.magnitude()>EPS) or np.any(local!=0.)):
            raise ValueError('non-static animator cannot enter this frozen diagnostic')
        p,r = keys[0]
        surfaces.append(solid(node.attrib['name'], node.attrib['type'], node.find('dimensions'),p,r))
    for node in root.findall('robot'):
        if node.attrib.get('fixed') != 'true' or len(node.findall('base_link'))!=1:
            raise ValueError('unsupported scene robot outside observing-vehicle include')
        link = node.find('base_link')
        origin, rotation = pose(link.find('origin'))
        p,r = pose(node.find('world_transform'))
        surfaces.append(solid(node.attrib['name'], link.attrib['type'],link.find('dimensions'),
                              p+r.apply(origin),r*rotation))
    if not surfaces:
        raise ValueError('scene contains no modeled surface')
    return Scene(tuple(surfaces))
