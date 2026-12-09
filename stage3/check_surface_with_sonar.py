"""Filter optical surface samples against independently repeated horizontal echoes.

This only marks a corroborated subset. It does not move optical points, assign
echoes an object height, or create faces from sound or an object model.
"""

import argparse
import json
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree


XY_RADIUS_M = .12
MIN_SWEEPS = 2


def supported_subset(xyz, faces, echo_xyz, radius=XY_RADIUS_M):
    if len(echo_xyz) == 0:
        raise ValueError('independent echo support is empty')
    dist,_=cKDTree(echo_xyz[:,:2]).query(xyz[:,:2],distance_upper_bound=radius)
    keep=np.isfinite(dist)
    tri=faces[np.all(keep[faces],axis=1)]
    ids=np.cumsum(keep)-1
    return keep, ids[tri].astype(np.int32)


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('stereo',type=Path)
    ap.add_argument('sonar',type=Path)
    ap.add_argument('out',type=Path)
    args=ap.parse_args()
    with np.load(args.stereo) as optical, np.load(args.sonar) as sonar:
        if (str(optical['frame'])!=str(sonar['frame']) or int(optical['anchor_tick_ns'])!=int(sonar['anchor_tick_ns'])):
            raise ValueError('do not match sensors with different local frames or epochs')
        echoes=sonar['xyz'][sonar['support_sweeps'] >= MIN_SWEEPS]
        keep,faces=supported_subset(optical['xyz'],optical['faces'],echoes)
        result=dict(xyz=optical['xyz'][keep],rgb=optical['rgb'][keep],faces=faces,support=optical['support'][keep],
                    frame=optical['frame'],anchor_tick_ns=optical['anchor_tick_ns'])
    if args.out.exists():
        raise FileExistsError(args.out)
    np.savez_compressed(args.out,**result)
    summary=dict(scope='corroborated optical subset; not a whole-scene map',
                 echo_support_sweeps=MIN_SWEEPS,xy_gate_m=XY_RADIUS_M,echoes=len(echoes),
                 retained_stereo_vertices=int(np.count_nonzero(keep)),input_stereo_vertices=len(keep),
                 retained_stereo_faces=len(faces),truth_role='not an input')
    args.out.with_suffix('.json').write_text(json.dumps(summary,indent=2)+'\n')
    print(json.dumps(summary,indent=2))


if __name__=='__main__':
    main()
