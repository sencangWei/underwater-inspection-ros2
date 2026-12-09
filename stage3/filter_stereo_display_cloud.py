"""Optional stereo surface display denoising. Does not update occupancy or controls."""

import argparse
import json
from pathlib import Path

import numpy as np
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components
from scipy.spatial import cKDTree


# Current reconstruction contract: 6 cm voxelized measurements. Four cells
# for local density and two cells for the fringe of a corroborated patch.
VOXEL_M = .06
RADIUS_M = 4*VOXEL_M
SURFACE_FRINGE_M = 2*VOXEL_M
MIN_NEIGHBORS = 28
MIN_FACE_COMPONENT_VERTICES = 12


def coherent_surface_vertices(faces, n):
    if len(faces)==0:
        return np.empty(0,dtype=np.int64)
    edges=np.concatenate((faces[:,[0,1]],faces[:,[1,2]],faces[:,[0,2]]))
    graph=coo_matrix((np.ones(len(edges),dtype=bool),(edges[:,0],edges[:,1])),shape=(n,n)).tocsr()
    _,labels=connected_components(graph,directed=False)
    used=np.unique(faces)
    sizes=np.bincount(labels)
    return used[sizes[labels[used]]>=MIN_FACE_COMPONENT_VERTICES]


def display_masks(xyz, faces):
    """Use real stereo faces to protect sparsely sampled parts of a surface."""
    if (xyz.ndim!=2 or xyz.shape[1]!=3 or not len(xyz) or not np.isfinite(xyz).all()
            or faces.ndim!=2 or faces.shape[1]!=3 or not np.issubdtype(faces.dtype,np.integer)
            or (len(faces) and (faces.min()<0 or faces.max()>=len(xyz)))):
        raise ValueError('expected finite XYZ and in-range triangular face indices')
    local_count=cKDTree(xyz).query_ball_point(xyz,RADIUS_M,return_length=True)-1
    dense=local_count>=MIN_NEIGHBORS
    seeds=coherent_surface_vertices(faces,len(xyz))
    band=np.zeros(len(xyz),dtype=bool)
    if len(seeds):
        dist,_=cKDTree(xyz[seeds]).query(xyz,distance_upper_bound=SURFACE_FRINGE_M)
        band=np.isfinite(dist)
    return dense,band


def subset(cloud, keep):
    """Preserve RGB and positions; drop affected faces, never synthesize new ones."""
    indices=np.full(len(keep),-1,dtype=np.int64)
    indices[keep]=np.arange(keep.sum())
    faces=indices[cloud['faces']]
    return dict(xyz=cloud['xyz'][keep],rgb=cloud['rgb'][keep],support=cloud['support'][keep],
                faces=faces[(faces>=0).all(axis=1)].astype(np.int32),
                anchor_tick_ns=cloud['anchor_tick_ns'],frame=cloud['frame'])


def run(source, out):
    with np.load(source,allow_pickle=False) as d:
        cloud={k:d[k] for k in ('xyz','rgb','support','faces','anchor_tick_ns','frame')}
    xyz=cloud['xyz']
    if (str(cloud['frame'])!='stage3_odom' or cloud['rgb'].shape!=(len(xyz),3)
            or cloud['support'].shape!=(len(xyz),)):
        raise ValueError('input must be the local stereo observation map, not an occupancy tree')
    dense,band=display_masks(xyz,cloud['faces'])
    keep=dense|band
    if not keep.any():
        raise ValueError('no corroborated display surface')
    out.mkdir(parents=True,exist_ok=False)
    for name,mask in (('radius_control',dense),('protected_surface',keep)):
        np.savez_compressed(out/f'{name}.npz',**subset(cloud,mask))
    report=dict(source=str(source),input_points=len(xyz),radius_only=int(dense.sum()),
                original_face_band=int(band.sum()),extra_points_protected_by_faces=int((band&~dense).sum()),
                retained=int(keep.sum()),removed=int((~keep).sum()),
                radius_m=RADIUS_M,min_neighbors=MIN_NEIGHBORS,fringe_m=SURFACE_FRINGE_M,
                min_face_component_vertices=MIN_FACE_COMPONENT_VERTICES,
                scope='offline display only; no new points, faces, free-space votes or control')
    (out/'summary.json').write_text(json.dumps(report,indent=2)+'\n')
    print(json.dumps(report,indent=2))


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('source',type=Path)
    p.add_argument('out',type=Path)
    a=p.parse_args()
    run(a.source.resolve(),a.out.resolve())


if __name__=='__main__':
    main()
