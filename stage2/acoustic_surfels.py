"""Real-time surfel builder with the frozen solver's exact neighbourhood order."""
from math import hypot

import numpy as np
from scipy.spatial import cKDTree


def build(points, indices, policy):
    xy, nn, offsets = [], [], []
    coordinates = points.tolist()
    bins = indices.tolist()
    max_index = policy['maximum_index_distance']
    max_gap = policy['maximum_neighbour_index_gap']
    max_distance = policy['maximum_neighbour_distance_m']
    for i, (x, y) in enumerate(coordinates):
        cluster = [i]
        for direction in (-1, 1):
            last = i
            j = i + direction
            while (0 <= j < len(bins) and abs(bins[j]-bins[i]) <= max_index and abs(bins[j]-bins[last]) <= max_gap):
                other_x, other_y = coordinates[j]
                distance = hypot(other_x-x, other_y-y)
                # Keep the original comparison at its numerical boundary.
                if abs(distance-max_distance) < 1e-12:
                    distance = np.linalg.norm(points[j]-points[i])
                if not distance <= max_distance:
                    break
                cluster.append(j)
                last, j = j, j+direction
        if len(cluster) < policy['minimum_neighbours']:
            continue
        support = points[cluster]
        _, s, axes = np.linalg.svd(support-support.mean(axis=0), full_matrices=False)
        if (np.ptp(support@axes[0]) < policy['minimum_support_length_m'] or
                s[1] > s[0]*policy['maximum_centered_svd_ratio']):
            continue
        xy.append(points[i])
        nn.append(axes[1])
        offsets.append(indices[i])
    return np.asarray(xy).reshape(-1,2), np.asarray(nn).reshape(-1,2), np.asarray(offsets,dtype=int)


class FastSurfels:
    def __init__(self, points, indices, policy):
        self.points, self.normals, self.indices = build(points,indices,policy)
        self.tree = cKDTree(self.points) if len(self.points) else None
