"""Project a native 3D planning volume into a 2D Nav2 OccupancyGrid npz."""
import argparse
import json
import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'stage4'))
from volume_planner import Volume, FREE, OCCUPIED, UNKNOWN
from flat_nav2 import slab_cells


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('volume', type=Path)
    ap.add_argument('output', type=Path)
    ap.add_argument('--depth', type=float, required=True, help='local_ned depth centre (m)')
    ap.add_argument('--half-height', type=float, default=.40)
    args = ap.parse_args()
    vol = Volume.read(args.volume)
    proj = slab_cells(vol, args.depth, args.half_height)
    rows = proj[:, ::-1].T
    values = np.where(rows == FREE, 0, np.where(rows == OCCUPIED, 100, -1)).astype(np.int8)
    origin = np.array([float(vol.origin[0]),
                       float(-vol.origin[1] - proj.shape[1] * vol.step), 0.0])
    args.output.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(args.output / 'stitched_octomap_grid.npz', grid=values,
                        resolution=vol.step, origin=origin, frame='stage3_map')
    summary = dict(source=str(args.volume), depth_m=args.depth,
                   half_height_m=args.half_height, shape=list(values.shape),
                   origin=origin.tolist(), resolution_m=vol.step,
                   free=int((values == 0).sum()), occupied=int((values == 100).sum()),
                   unknown=int((values == -1).sum()))
    (args.output / 'nav2_base.json').write_text(json.dumps(summary, indent=2) + '\n')
    print(json.dumps(summary, indent=2))


if __name__ == '__main__':
    main()
