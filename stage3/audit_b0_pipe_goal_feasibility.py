"""Isolated geometry ceiling for B0 pipe query feasibility, never a map input."""

import argparse
from hashlib import sha256
from itertools import product
import json
import math
from pathlib import Path
import sys
from xml.etree import ElementTree as ET

import numpy as np
from scipy.ndimage import distance_transform_edt
from scipy.spatial.transform import Rotation

from pipe_view_coverage import ALTERNATE_GOAL_NED, PIPE_PROBES_NED

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'stage4'))
from volume_planner import CertifiedSpace, FREE, OCCUPIED, Volume


START_NED = PIPE_PROBES_NED['upper_start']
ORIGINAL_GOAL_NED = PIPE_PROBES_NED['upper_goal']
CLEARANCE_M = .55
BOUNDS_NED = ((-.5, 4.2), (-1.5, 2.2), (1.4, 4.6))
RESOLUTIONS_M = (.10, .05)
ALIGNED = (0., 0., 0.)


def read_geometry(scene_bytes):
    root = ET.fromstring(scene_bytes)
    includes = [node for node in root.findall('include')
                if node.find("arg[@name='vehicle_name'][@value='bluerov2']") is not None]
    if len(includes) != 1:
        raise ValueError('expected one BlueROV2 spawn in the archived world')
    args = {item.get('name'): item.get('value') for item in includes[0].findall('arg')}
    spawn, rpy = (np.asarray([float(x) for x in args[key].split()]) for key in ('xyz','rpy'))
    if spawn.shape != (3,) or rpy.shape != (3,) or not np.isfinite(spawn).all() or not np.allclose(rpy, 0.):
        raise ValueError('geometry diagnostic assumes aligned finite B0 spawn')
    geometry = {}
    for name, expected_axis in (('pipeline',(0.,1.,0.)), ('pillar_main',(0.,0.,1.))):
        obj = root.find(f"static[@name='{name}'][@type='cylinder']")
        if obj is None:
            raise ValueError(f'missing cylinder {name}')
        dim, pose = (obj.find(tag) for tag in ('dimensions','world_transform'))
        center = np.asarray([float(x) for x in pose.get('xyz').split()])
        rpy = [float(x) for x in pose.get('rpy').split()]
        radius, length = (float(dim.get(k)) for k in ('radius','height'))
        if (center.shape != (3,) or len(rpy)!=3 or
                not np.isfinite([*center,*rpy,radius,length]).all() or min(radius,length)<=0.):
            raise ValueError(f'invalid cylinder pose or dimensions: {name}')
        axis = Rotation.from_euler('xyz',rpy).apply((0.,0.,1.))
        if not np.allclose(np.abs(axis),expected_axis,atol=1e-9):
            raise ValueError(f'unexpected cylinder axis: {name}')
        # Estimated map uses local horizontal offsets and absolute positive depth.
        geometry[name] = dict(center_ned_m=tuple(center-np.array([*spawn[:2],0.])),
                              axis_ned=expected_axis,radius_m=radius,length_m=length)
    return geometry


def fixture(geometry, step, offset_cells=ALIGNED):
    lower, upper = np.asarray(BOUNDS_NED).T
    origin = np.rint(lower/step)*step+np.asarray(offset_cells)*step
    shape = np.rint((upper-lower)/step).astype(int)
    axes = [a+step*(np.arange(n)+.5) for a,n in zip(origin,shape)]
    grid = np.meshgrid(*axes,indexing='ij',sparse=True)
    occupied = np.zeros(shape,dtype=bool)
    for solid in geometry.values():
        delta = [coord-center for coord,center in zip(grid,solid['center_ned_m'])]
        ax = int(np.argmax(solid['axis_ned']))
        squared = sum(dx**2 for i,dx in enumerate(delta) if i!=ax)
        occupied |= (squared<=solid['radius_m']**2)&(np.abs(delta[ax])<=solid['length_m']/2.)
    # Center sampling and free elsewhere are intentionally optimistic. The
    # standard planner still applies its full-cell distance bound unchanged.
    return Volume(np.where(occupied,OCCUPIED,FREE),origin,step,'local_ned')


def clearance_grid(volume):
    padded = np.pad(volume.voxels==FREE,1)
    return np.maximum(0.,distance_transform_edt(padded,sampling=volume.step)[1:-1,1:-1,1:-1]
                      -math.sqrt(3.)*volume.step)


def assess_query(volume, cert, clearance, goal, pipe_north):
    result = dict(start_ned_m=START_NED, goal_ned_m=goal, goal_certified=cert.contains(goal),
                  start_clearance_m=float(clearance[volume.index(START_NED)]),
                  goal_clearance_m=float(clearance[volume.index(goal)]))
    for key,fixed in (('fixed_depth',True), ('three_dimensional',False)):
        path = cert.plan(START_NED,goal,fixed_depth=fixed)
        record = dict(result='ROUTE' if path else 'STOP',route_ned_m=path)
        if path:
            crossing = [a[2]+(b[2]-a[2])*(pipe_north-a[0])/(b[0]-a[0])
                        for a,b in zip(path,path[1:]) if a[0]!=b[0]
                        and min(a[0],b[0]) <= pipe_north <= max(a[0],b[0])]
            record.update(crossing_depths_m=crossing,max_depth_m=max(p[2] for p in path),
                          all_segments_certified=all(cert.edge_free(a,b) for a,b in zip(path,path[1:])))
        result[key] = record
    return result


def assess(scene):
    payload = scene.read_bytes()
    geometry = read_geometry(payload)
    pipe = geometry['pipeline']
    report = dict(
        scope='synthetic analytic ceiling only, not sensor evidence or a measured map input',
        obstacles_included=list(geometry), other_cells_assumed_free=True, publishes_topics=False,
        source_scene=str(scene), source_scene_sha256=sha256(payload).hexdigest(),
        fixture_bounds_ned_m=BOUNDS_NED, clearance_m=CLEARANCE_M, cylinders=geometry,
        original_goal_exact_point_distance_to_pipe_m=math.hypot(
            ORIGINAL_GOAL_NED[0]-pipe['center_ned_m'][0],
            ORIGINAL_GOAL_NED[2]-pipe['center_ned_m'][2])-pipe['radius_m'],
        resolutions={})
    queries = {'original_goal':ORIGINAL_GOAL_NED,'alternate_goal':ALTERNATE_GOAL_NED}
    for step in RESOLUTIONS_M:
        row = {}
        for label, solids in (('ideal_observed_with_pipe_and_pillar',geometry), ('empty_control',{})):
            volume = fixture(solids,step)
            cert = CertifiedSpace(volume,CLEARANCE_M)
            clearance = clearance_grid(volume)
            row[label] = {k:assess_query(volume,cert,clearance,g,pipe['center_ned_m'][0])
                          for k,g in queries.items()}
        sensitivity = []
        for phase in product((0.,.5),repeat=3):
            volume = fixture(geometry,step,phase)
            clearance = clearance_grid(volume)
            sensitivity.append(dict(origin_offset_cells=phase,endpoint_clearance_m={
                k:float(clearance[volume.index(g)]) for k,g in queries.items()}))
        row['endpoint_alignment_sensitivity_only'] = sensitivity
        report['resolutions'][f'{step:.2f}'] = row
    return report


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('world',type=lambda p:Path(p).resolve(),help='archived cross-pipe world.scn')
    args = parser.parse_args()
    print(json.dumps(assess(args.world),indent=2))
