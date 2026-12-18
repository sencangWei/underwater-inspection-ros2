"""Project certified 3D safe voxels (any depth in a band) to a 2D Nav2 map."""
import argparse
import json
import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'stage4'))
from volume_planner import Volume, CertifiedSpace


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('volume', type=Path)
    ap.add_argument('output', type=Path)
    ap.add_argument('--clearance', type=float, default=.55)
    ap.add_argument('--min-depth', type=float, default=1.5)
    ap.add_argument('--max-depth', type=float, default=3.5)
    args = ap.parse_args()
    vol = Volume.read(args.volume)
    safe = CertifiedSpace(vol, args.clearance).safe
    lo = max(0, int(round((args.min_depth - vol.origin[2]) / vol.step)))
    hi = min(vol.voxels.shape[2], int(round((args.max_depth - vol.origin[2]) / vol.step)))
    mask = safe[:, :, lo:hi].any(axis=2)
    rows = mask[:, ::-1].T
    values = np.where(rows, 0, -1).astype(np.int8)
    origin = np.array([float(vol.origin[0]),
                       float(-vol.origin[1] - mask.shape[1] * vol.step), 0.0])
    args.output.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(args.output / 'stitched_octomap_grid.npz', grid=values,
                        resolution=vol.step, origin=origin, frame='stage3_map')
    summary = dict(source=str(args.volume), clearance_m=args.clearance,
                   min_depth_m=args.min_depth, max_depth_m=args.max_depth,
                   shape=list(values.shape), origin=origin.tolist(),
                   resolution_m=vol.step, free=int((values == 0).sum()),
                   unknown=int((values == -1).sum()))
    (args.output / 'nav2_safe_union.json').write_text(json.dumps(summary, indent=2) + '\n')
    print(json.dumps(summary, indent=2))


if __name__ == '__main__':
    main()
