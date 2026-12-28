"""Goal-directed exploration of a growing local NED map. No ROS or scene inputs."""
import math

import numpy as np
from scipy.ndimage import distance_transform_edt, label
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import dijkstra

from b0.mapping.volume import CertifiedSpace, UNKNOWN


def _costs(component, source):
    """Six-connected distance field. Adjacent centres share a certified face."""
    ids = np.full(component.shape, -1, dtype=np.int32)
    count = int(component.sum())
    ids[component] = np.arange(count)
    edges = []
    for axis in range(3):
        view = np.moveaxis(ids, axis, 0)
        a, b = view[:-1], view[1:]
        valid = (a >= 0) & (b >= 0)
        edges.append((a[valid], b[valid]))
    rows, cols = (np.concatenate(x) for x in zip(*edges))
    graph = coo_matrix((np.ones(len(rows)), (rows, cols)), shape=(count, count))
    return dijkstra(graph.tocsr(), directed=False, indices=int(ids[source]),
                    return_predecessors=True)


class UnknownGoal:
    """Replan only through measured water. Remember explored viewpoints in metres."""

    def __init__(self, goal, *, tracking_margin=0.):
        if not math.isfinite(tracking_margin) or tracking_margin < 0:
            raise ValueError('invalid tracking margin')
        self.clearance = .55 + tracking_margin
        self.goal = tuple(map(float, goal))
        if len(self.goal) != 2 or not all(map(math.isfinite, self.goal)):
            raise ValueError('expected finite XY goal')
        self.visited = []
        self.approach = None

    def plan(self, volume, start):
        start = tuple(start)
        space = CertifiedSpace(volume, self.clearance)
        self.coverage = space.clearance_counts(start)
        if not space.contains(start):
            return 'start_uncertified', []
        source = volume.index(start)
        labels, _ = label(space.safe)
        component = labels == labels[source]
        indices = np.argwhere(component)
        points = volume.origin + (indices + .5) * volume.step
        costs, parents = _costs(component, source)
        column = volume.index((*self.goal, start[2]))[:2]
        targets = np.all(indices[:, :2] == column, axis=1)
        if targets.any():
            status = 'goal'
            last = int(np.argmin(np.where(targets, costs, np.inf)))
        else:
            if not np.any(volume.voxels == UNKNOWN):
                return 'no_reachable_frontier', []
            # A certified viewpoint lies one clearance radius back from the
            # unknown boundary. An observed wall alone is not a frontier.
            unknown_distance = distance_transform_edt(volume.voxels != UNKNOWN,
                                                      sampling=volume.step)
            frontier = unknown_distance[component] <= self.clearance + (math.sqrt(3) + 1) * volume.step
            if not self.visited or math.dist(start, self.visited[-1]) >= volume.step:
                self.visited.append(start)
            # During incremental execution, passing within the revisit radius
            # does not mean the selected viewpoint has been reached. Keep only
            # a still reachable frontier in this new map, never an old path.
            approaching = np.zeros_like(frontier)
            if self.approach is not None and math.dist(start, self.approach) > volume.step:
                approaching = frontier & (np.linalg.norm(points - self.approach, axis=1) < volume.step/2)
            for seen in self.visited:
                frontier &= np.linalg.norm(points - seen, axis=1) > max(.4, 2 * volume.step)
            frontier |= approaching
            if not frontier.any():
                return 'no_reachable_frontier', []
            # Rank by known travel plus estimated remaining travel. Allow a
            # temporarily increasing goal distance, including a full retreat.
            remaining = np.linalg.norm(points[:, :2] - self.goal, axis=1)
            score = costs * volume.step + 1.5 * remaining
            last = int(np.argmin(np.where(frontier, score, np.inf)))
            status = 'frontier'

        path = []
        while costs[last] > 0:
            path.append(tuple(points[last]))
            last = int(parents[last])
        path.reverse()
        if status == 'goal':
            end = (*self.goal, path[-1][2] if path else start[2])
            path.append(end)
        # Shortcuts must themselves be certified, even between safe endpoints.
        result = [start]
        while path:
            for i in range(len(path) - 1, -1, -1):
                if space.edge_free(result[-1], path[i]):
                    result.append(path[i])
                    path = path[i + 1:]
                    break
            else:
                return 'uncertified_edge', []
        self.approach = result[-1] if status == 'frontier' else None
        return status, result
