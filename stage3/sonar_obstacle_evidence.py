"""Veto-only obstacle evidence from repeated, elevation-unresolved MSIS echoes.

All inputs and queries here use one fixed stage3_odom FLU gauge. Possible hit
bands describe nominal beam and range-bin bounds, not measured heights or
occupied voxels. No result in this module can grant clearance.
"""

from dataclasses import dataclass
import math
from xml.etree import ElementTree

import numpy as np
from scipy.spatial import cKDTree

if __package__:
    from .local_mapping_odom import ODOM
else:
    from local_mapping_odom import ODOM


# Same XY and time gates as the existing repeated acoustic-outline candidate.
REPEAT_RADIUS_M = .15
REPEAT_DELAY_NS = 1_000_000_000


@dataclass(frozen=True)
class BeamEnvelope:
    """Native simulated beam aperture and nominal range quantization."""

    half_horizontal_rad: float
    half_vertical_rad: float
    half_bin_m: float

    @classmethod
    def from_scene(cls, scene):
        sensor = ElementTree.parse(scene).find(".//sensor[@name='msis'][@type='msis']")
        if sensor is None:
            raise ValueError('missing recorded MSIS sensor')
        specs, settings = sensor.find('specs'), sensor.find('settings')
        if specs is None or settings is None:
            raise ValueError('missing recorded MSIS aperture or range grid')
        try:
            horizontal = float(specs.attrib['horizontal_beam_width'])
            vertical = float(specs.attrib['vertical_beam_width'])
            bins = int(specs.attrib['bins'])
            near, far = (float(settings.attrib[k]) for k in ('range_min', 'range_max'))
        except (KeyError, ValueError) as error:
            raise ValueError('invalid recorded MSIS aperture or range grid') from error
        if not (0 < horizontal < 180 and 0 < vertical < 180 and bins >= 2
                and math.isfinite(far) and 0 < near < far):
            raise ValueError('invalid recorded MSIS aperture or range grid')
        return cls(math.radians(horizontal/2), math.radians(vertical/2), (far-near)/(2*(bins-1)))

    def offsets(self, ray, beam_to_flu):
        """Bound hit displacement from its placed central-ray endpoint.

        For the whole nominal angular sector, decompose the offset along
        the central unit ray, its azimuth tangent and the sonar plane normal.
        Triangle inequalities give an XY disk radius and a separate Z bound.
        They include quantization, not unmeasured pose/calibration error.
        """
        length = math.hypot(ray[0], ray[1])
        if length <= 0 or ray[2] != 0:
            raise ValueError('expected a positive range projected on the sonar plane')
        x, y = ray[:2]/length
        axes = beam_to_flu @ np.array(((x,-y,0.),(y,x,0.),(0.,0.,1.)))
        alpha, beta = self.half_horizontal_rad, self.half_vertical_rad
        magnitude = length+self.half_bin_m
        extent = np.array((self.half_bin_m+magnitude*(1-math.cos(alpha)*math.cos(beta)),
                           magnitude*math.sin(alpha), magnitude*math.sin(beta)))
        return float(np.linalg.norm(axes[:2],axis=0)@extent), float(np.abs(axes[2])@extent)


@dataclass(frozen=True)
class SonarObstacleEvidence:
    xy_m: np.ndarray
    horizontal_margin_m: np.ndarray
    possible_z_m: np.ndarray
    tick_ns: np.ndarray
    sweep_id: np.ndarray
    anchor_tick_ns: int

    @classmethod
    def from_outline(cls, arrays, *, through_tick_ns=None):
        if str(arrays['frame']) != ODOM:
            raise ValueError('sonar constraints require stage3_odom FLU')
        anchor = int(arrays['anchor_tick_ns'])
        xyz = np.asarray(arrays['xyz'], dtype=float)
        margin = np.asarray(arrays['horizontal_margin_m'], dtype=float)
        bands = np.asarray(arrays['possible_z_m'], dtype=float)
        ticks, sweeps = (np.asarray(arrays[k]) for k in ('tick_ns','sweep_id'))
        n = len(xyz)
        if (xyz.shape != (n,3) or margin.shape != (n,) or bands.shape != (n,2)
                or ticks.shape != (n,) or sweeps.shape != (n,)
                or not np.issubdtype(ticks.dtype,np.integer) or not np.issubdtype(sweeps.dtype,np.integer)
                or not all(np.isfinite(a).all() for a in (xyz,margin,bands))
                or np.any(margin<0) or np.any(bands[:,0]>bands[:,1])
                or np.any(ticks<anchor) or np.any(sweeps<0)
                or np.any(xyz[:,2]<bands[:,0]) or np.any(xyz[:,2]>bands[:,1])):
            raise ValueError('invalid recorded sonar envelopes')
        if through_tick_ns is not None:
            chosen = ticks<=through_tick_ns
            xyz, margin, bands, ticks, sweeps = (v[chosen] for v in (xyz,margin,bands,ticks,sweeps))
        xy = xyz[:,:2]
        nearby = cKDTree(xy).query_ball_point(xy, REPEAT_RADIUS_M)
        repeat = np.zeros(len(xy),dtype=bool)
        for i, adjacent in enumerate(nearby):
            repeat[i] = any(sweeps[i]!=sweeps[j] and abs(int(ticks[i])-int(ticks[j]))>=REPEAT_DELAY_NS
                            and bands[i,0]<=bands[j,1] and bands[j,0]<=bands[i,1] for j in adjacent)
        return cls(xy[repeat],margin[repeat],bands[repeat],ticks[repeat],sweeps[repeat],anchor)

    def match_edge(self, start_flu, end_flu, clearance_m):
        """Indices of possible obstructions along one swept segment.

        Expand each disk and Z interval by the swept radius. This product
        bounds a sphere's swept clearance conservatively. Test XY minimization
        only over the exact segment fraction that intersects the expanded Z
        interval. A non-hit is not a free-space observation.
        """
        start, end = (np.asarray(x, dtype=float) for x in (start_flu,end_flu))
        if (start.shape!=(3,) or end.shape!=(3,) or not np.isfinite([start,end]).all()
                or not math.isfinite(clearance_m) or clearance_m<0):
            raise ValueError('expected finite FLU segment and nonnegative clearance')
        delta = end-start
        lo, hi = self.possible_z_m.T + np.array((-clearance_m,clearance_m))[:,None]
        if abs(delta[2])<=1e-12:
            lower, upper = np.zeros_like(lo), np.ones_like(hi)
            eligible = (lo-1e-12<=start[2]) & (start[2]<=hi+1e-12)
        else:
            first, last = (lo-start[2])/delta[2], (hi-start[2])/delta[2]
            lower, upper = np.maximum(np.minimum(first,last),0.), np.minimum(np.maximum(first,last),1.)
            eligible = lower<=upper+1e-12
        idx = np.flatnonzero(eligible)
        offsets = self.xy_m[idx]-start[:2]
        distance_sq = delta[:2]@delta[:2]
        if distance_sq>0:
            fraction = np.clip(offsets@delta[:2]/distance_sq,lower[idx],upper[idx])
            offsets -= fraction[:,None]*delta[:2]
        limit = self.horizontal_margin_m[idx]+clearance_m+1e-12
        return idx[np.einsum('ij,ij->i',offsets,offsets)<=limit**2]

    def blocks_edge(self, start_flu, end_flu, clearance_m):
        return bool(len(self.match_edge(start_flu,end_flu,clearance_m)))
