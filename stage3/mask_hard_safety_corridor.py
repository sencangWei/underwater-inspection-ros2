#!/usr/bin/env python3
"""Intersect a 2D Nav2 base map with the pilot's hard safety corridor."""

import argparse
import json
import math
import sys
from pathlib import Path

import numpy as np
from scipy.ndimage import label

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from live_opti_acoustic_box_loop import BOX_CENTER, BOX_HALF_WIDTH, MAIN_PILLAR, SIDE_PILLAR


# Keep these in sync with live_opti_acoustic_nav_route.within_corridor.
BOX_CLEARANCE_M = .45
MAIN_PILLAR_CLEARANCE_M = 1.20
SIDE_PILLAR_CLEARANCE_M = 1.00


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('base_map', type=Path, help='safe-union stitched_octomap_grid.npz')
    ap.add_argument('out', type=Path)
    ap.add_argument('--margin', type=float, default=.12,
                    help='extra planning margin added to every hard clearance (default 0.12 m; '
                         'larger margins disconnect the current narrow south branch in Nav2)')
    ap.add_argument('--blocked-value', type=int, choices=(-1, 100), default=100,
                    help='grid value written for hard-corridor cells (100 keeps Nav2 inflation active)')
    args = ap.parse_args()
    if not math.isfinite(args.margin) or args.margin < 0:
        raise ValueError('margin must be finite and non-negative')
    data = np.load(args.base_map.resolve(), allow_pickle=False)
    grid = np.asarray(data['grid'], dtype=np.int8)
    res = float(data['resolution'])
    origin = np.asarray(data['origin'], dtype=float)
    frame = str(data['frame'])
    if frame != 'stage3_map':
        raise ValueError('expected a stage3_map 2D base grid')
    xs = origin[0] + (np.arange(grid.shape[1]) + .5) * res
    ys = origin[1] + (np.arange(grid.shape[0]) + .5) * res
    XX, YY = np.meshgrid(xs, ys)
    # Pilot/reference local NED is (stage3_map x, -stage3_map y).
    lx, ly = XX, -YY
    bx, by = lx - BOX_CENTER[0], ly - BOX_CENTER[1]
    box_clear = np.hypot(np.maximum(0., np.abs(bx) - BOX_HALF_WIDTH),
                         np.maximum(0., np.abs(by) - BOX_HALF_WIDTH))
    main_dist = np.hypot(lx - MAIN_PILLAR[0], ly - MAIN_PILLAR[1])
    side_dist = np.hypot(lx - SIDE_PILLAR[0], ly - SIDE_PILLAR[1])
    box_bad = box_clear < BOX_CLEARANCE_M + args.margin
    main_bad = main_dist < MAIN_PILLAR_CLEARANCE_M + args.margin
    side_bad = side_dist < SIDE_PILLAR_CLEARANCE_M + args.margin
    forbidden = box_bad | main_bad | side_bad
    free_before = grid == 0
    removed = free_before & forbidden
    out_grid = grid.copy()
    out_grid[removed] = args.blocked_value
    free_after = out_grid == 0
    labels, count = label(free_after, structure=np.ones((3, 3), dtype=int))
    sizes = sorted((int(v) for v in np.bincount(labels.ravel())[1:]), reverse=True)
    args.out.mkdir(parents=True, exist_ok=False)
    np.savez_compressed(args.out / 'stitched_octomap_grid.npz', grid=out_grid,
                        resolution=res, origin=origin, frame=frame)
    summary = dict(source=str(args.base_map.resolve()), margin_m=args.margin,
                   blocked_value=args.blocked_value,
                   thresholds=dict(box_clearance_m=BOX_CLEARANCE_M + args.margin,
                                   main_pillar_distance_m=MAIN_PILLAR_CLEARANCE_M + args.margin,
                                   side_pillar_distance_m=SIDE_PILLAR_CLEARANCE_M + args.margin),
                   geometry=dict(box_center_local=BOX_CENTER, box_half_width_m=BOX_HALF_WIDTH,
                                 main_pillar_local=MAIN_PILLAR, side_pillar_local=SIDE_PILLAR),
                   free_before=int(free_before.sum()), removed=int(removed.sum()),
                   removed_by_box=int((free_before & box_bad).sum()),
                   removed_by_main_pillar=int((free_before & main_bad).sum()),
                   removed_by_side_pillar=int((free_before & side_bad).sum()),
                   free_after=int(free_after.sum()), components=int(count),
                   largest_component=sizes[0] if sizes else 0)
    (args.out / 'hard_corridor.json').write_text(json.dumps(summary, indent=2) + '\n')
    print(json.dumps(summary, indent=2))


if __name__ == '__main__':
    main()
