#!/usr/bin/env python3
"""Fuse multiple aligned FLS-fused planning volumes into one conservative map."""

import argparse
import json
import math
import sys
from pathlib import Path

import numpy as np
from scipy.ndimage import binary_closing, generate_binary_structure, label
from scipy.spatial import cKDTree

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parent / 'stage4'))

from volume_planner import CertifiedSpace, FREE, OCCUPIED, UNKNOWN, Volume


def occ_points(volume):
    return volume.origin + (np.argwhere(volume.voxels == OCCUPIED) + .5) * volume.step


def find_shift(volume, base_tree, step):
    pts = occ_points(volume)
    if not len(pts):
        raise ValueError('source volume has no occupied voxels for alignment')
    coarse = []
    for dx in range(-30, 31, 2):
        for dy in range(-30, 31, 2):
            for dz in range(-12, 13, 2):
                shifted = pts + np.array([dx, dy, dz]) * step
                d, _ = base_tree.query(shifted, workers=-1)
                coarse.append((int((d < 0.12).sum()), dx, dy, dz))
    coarse.sort(reverse=True)
    _, bx, by, bz = coarse[0]
    fine = []
    for dx in range(bx - 2, bx + 3):
        for dy in range(by - 2, by + 3):
            for dz in range(bz - 2, bz + 3):
                shifted = pts + np.array([dx, dy, dz]) * step
                d, _ = base_tree.query(shifted, workers=-1)
                fine.append((int((d < 0.08).sum()), -round(float(d.mean()), 6), dx, dy, dz))
    fine.sort(reverse=True)
    return fine[0][2:], dict(best_coarse=coarse[0], best_fine=fine[0], fine_metric='max points<0.08m then min mean distance')


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--base', type=Path, required=True, help='trusted base planning_volume.npz')
    ap.add_argument('--add', type=Path, nargs='+', required=True, help='additional aligned source volumes')
    ap.add_argument('--out', type=Path, required=True)
    ap.add_argument('--close-voxels', type=int, default=0,
                    help='6-connected free-space closing iterations (fills <=N voxel unknown gaps; occupied untouched)')
    ap.add_argument('--clearance', type=float, default=.55)
    ap.add_argument('--min-depth', type=float, default=1.5)
    ap.add_argument('--max-depth', type=float, default=3.5)
    args = ap.parse_args()
    if args.close_voxels < 0:
        raise ValueError('close voxels cannot be negative')

    base = Volume.read(args.base)
    adds = [Volume.read(p) for p in args.add]
    step = base.step
    for v in adds:
        if not math.isclose(v.step, step, abs_tol=1e-6):
            raise ValueError('all source volumes must share the same resolution')
    # All observed leaves are on the same world lattice in stage3_map / local_ned.
    lo = np.minimum.reduce([base.origin] + [v.origin for v in adds])
    hi = np.maximum.reduce([base.origin + np.array(base.voxels.shape) * step]
                           + [v.origin + np.array(v.voxels.shape) * step for v in adds])
    shape = np.ceil((hi - lo) / step).astype(int)
    offsets = []
    for v in [base] + adds:
        raw = (v.origin - lo) / step
        rounded = np.rint(raw)
        if not np.allclose(raw, rounded, atol=1e-3):
            raise ValueError(f'volume origin does not align to common lattice: {v.origin} vs {lo}')
        offsets.append(rounded.astype(int))

    def project(v, offset, extra=(0, 0, 0)):
        out = np.full(shape, UNKNOWN, dtype=np.int8)
        off = offset + np.array(extra, dtype=int)
        i0 = np.maximum(off, 0)
        i1 = np.minimum(off + np.array(v.voxels.shape), shape)
        s0 = i0 - off
        s1 = s0 + (i1 - i0)
        if np.any(i1 <= i0):
            return out
        out[tuple(slice(a, b) for a, b in zip(i0, i1))] = v.voxels[
            tuple(slice(a, b) for a, b in zip(s0, s1))]
        return out

    base_grid = project(base, offsets[0])
    base_tree = cKDTree(occ_points(base))
    merged = base_grid.copy()
    align = [dict(source=str(args.base), mode='base', shift_voxels=[0, 0, 0])]
    for source, v, offset in zip(args.add, adds, offsets[1:]):
        shift, diag = find_shift(v, base_tree, step)
        grid = project(v, offset, shift)
        m = (merged == UNKNOWN) & (grid != UNKNOWN)
        added_free = int(((grid == FREE) & m).sum())
        added_occ = int(((grid == OCCUPIED) & m).sum())
        merged[m] = grid[m]
        align.append(dict(source=str(source), mode='aligned', offset_voxels=offset.tolist(),
                          shift_voxels=list(shift), added_free=added_free,
                          added_occupied=added_occ, diagnostics=diag))
    raw_merged = merged.copy()

    free = merged == FREE
    occupied = merged == OCCUPIED
    added_closing = 0
    if args.close_voxels > 0:
        closed = binary_closing(free, structure=generate_binary_structure(3, 1),
                                iterations=args.close_voxels)
        closing_add = (merged == UNKNOWN) & closed
        added_closing = int(closing_add.sum())
        merged[closing_add] = FREE

    volume = Volume(merged, lo, step, 'local_ned')
    raw_volume = Volume(raw_merged, lo, step, 'local_ned')

    def evaluate(v):
        cert = CertifiedSpace(v, args.clearance).safe
        zlo = max(0, int(round((args.min_depth - v.origin[2]) / step)))
        zhi = min(shape[2], int(round((args.max_depth - v.origin[2]) / step)))
        union = cert[:, :, zlo:zhi].any(axis=2)
        labels, count = label(union, structure=np.ones((3, 3), dtype=int))
        sizes = sorted((int(x) for x in np.bincount(labels.ravel())[1:]), reverse=True)
        return dict(certified_voxels=int(cert.sum()), union_cells=int(union.sum()),
                    components=int(count), largest_component=sizes[0] if sizes else 0,
                    free=int((v.voxels == FREE).sum()),
                    occupied=int((v.voxels == OCCUPIED).sum()),
                    unknown=int((v.voxels == UNKNOWN).sum()))

    args.out.mkdir(parents=True, exist_ok=False)
    volume.write(args.out / 'planning_volume.npz',
                 f'conservative multi-run fusion; base={args.base.name}; close_voxels={args.close_voxels}')
    summary = dict(scope='multi-run trusted fusion of FLS-fused native planning volumes',
                   base=str(args.base), sources=align, step_m=step,
                   common_origin_ned_m=lo.tolist(), common_shape=shape.tolist(),
                   close_voxels=args.close_voxels, closing_added_free_voxels=added_closing,
                   clearance_m=args.clearance, depth_band_m=[args.min_depth, args.max_depth],
                   raw_fusion=evaluate(raw_volume), fused=evaluate(volume),
                   output_volume=str(args.out / 'planning_volume.npz'))
    (args.out / 'summary.json').write_text(json.dumps(summary, indent=2, allow_nan=False) + '\n')
    print(json.dumps(summary, indent=2, allow_nan=False))


if __name__ == '__main__':
    main()
