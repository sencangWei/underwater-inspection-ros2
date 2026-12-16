"""Display only measured stereo triangles sharing enough edge connectivity."""

import argparse
from collections import defaultdict
import json
from pathlib import Path

import numpy as np
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components

from filter_stereo_display_cloud import MIN_FACE_COMPONENT_VERTICES, subset


def coherent_patch_cloud(cloud):
    xyz, faces = cloud['xyz'], cloud['faces']
    if (xyz.ndim != 2 or xyz.shape[1:] != (3,) or not np.isfinite(xyz).all()
            or faces.ndim != 2 or faces.shape[1:] != (3,)
            or not np.issubdtype(faces.dtype, np.integer)
            or (len(faces) and (faces.min() < 0 or faces.max() >= len(xyz)))):
        raise ValueError('expected finite stereo geometry with indexed triangles')
    first = {}
    joins = []
    # Touching a single vertex is not surface continuity.
    for row, (a, b, c) in enumerate(faces):
        if len({a, b, c}) != 3:
            continue
        for i, j in ((a, b), (b, c), (a, c)):
            anchor = first.setdefault((min(i, j), max(i, j)), row)
            if row != anchor:
                joins.append((row, anchor))
    graph_xy = np.asarray(joins, dtype=np.int64).reshape(-1, 2)
    graph = coo_matrix((np.ones(len(joins), dtype=bool), graph_xy.T),
                       shape=(len(faces), len(faces))).tocsr()
    _, labels = connected_components(graph, directed=False)
    groups = defaultdict(list)
    for row, label in enumerate(labels):
        groups[label].append(row)
    keep = np.zeros(len(xyz), dtype=bool)
    accepted = np.zeros(len(faces), dtype=bool)
    patches = []
    for group in groups.values():
        indices = np.unique(faces[group])
        if len(indices) < MIN_FACE_COMPONENT_VERTICES:
            continue
        keep[indices] = True
        accepted[group] = True
        points = xyz[indices]
        std = np.linalg.svd(points - points.mean(axis=0), compute_uv=False) / np.sqrt(len(points))
        patches.append(dict(vertices=len(indices), triangles=len(group), principal_spread_m=std.tolist()))
    patches.sort(key=lambda i: i['triangles'], reverse=True)
    return subset({**cloud, 'faces': faces[accepted]}, keep), patches


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('source', type=Path)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    with np.load(args.source, allow_pickle=False) as bag:
        source = {k: bag[k] for k in ('xyz', 'rgb', 'support', 'faces', 'anchor_tick_ns', 'frame')}
    if str(source['frame']) != 'stage3_odom':
        parser.error('a local stereo reconstruction is required')
    measured, patches = coherent_patch_cloud(source)
    args.output.mkdir(parents=True, exist_ok=False)
    np.savez_compressed(args.output/'coherent_patches.npz', **measured)
    report = dict(source=str(args.source), input_vertices=len(source['xyz']),
                  kept_vertices=len(measured['xyz']), kept_triangles=len(measured['faces']),
                  min_patch_vertices=MIN_FACE_COMPONENT_VERTICES, patches=patches,
                  scope='Display-only subset. Same positions, colors and measured triangles. No model or truth used.')
    (args.output/'summary.json').write_text(json.dumps(report, indent=2)+'\n')
    print(json.dumps(report, indent=2))


if __name__ == '__main__':
    main()
