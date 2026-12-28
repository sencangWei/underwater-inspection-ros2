"""Offline sensitivity study only. Hypothetical coverage never enters a live map."""
from pathlib import Path
import sys

import numpy as np
from scipy.ndimage import label, maximum_filter

root = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(root/'src'), str(root/'stage3')]
from b0.mapping.volume import CertifiedSpace, FREE, OCCUPIED, UNKNOWN, Volume
from b0.navigation.unknown_goal import UnknownGoal


def pitch_sweep(volume, start, needed, cap, scene):
    """Ideal ray touches only, assuming a level vehicle facing local +X."""
    import sonar_hardware
    from probability_map import ProbabilityMap
    from b0.mapping.sonar_cloud import fan_directions
    from scipy.spatial.transform import Rotation

    spec = sonar_hardware.read_layout(str(scene)).fls
    mount = Rotation.from_euler('xyz', spec.rpy)
    origin = start + spec.xyz
    rays = mount.apply(fan_directions(spec.beams, spec.horizontal_fov)[1:-1])
    model = ProbabilityMap(volume.origin, volume.voxels.shape)
    visible = np.zeros(volume.voxels.shape, bool)
    missing = volume.voxels == UNKNOWN
    print('pitch_limit_deg extra_start_touched extra_cap_touched cap_still_unknown')
    for angle in range(0, 81, 5):
        for pitch in ({angle, -angle} if angle else [0]):
            # Ignore occlusion, noise and absent returns. No live sensor movement.
            ends = origin + Rotation.from_euler('y', pitch, degrees=True).apply(rays) * 1.5
            keys, _ = model.trace(origin, ends, max(.30, spec.range_min), 1.5)
            visible.flat[keys] = True
        if angle in (0, 20, 40, 60, 80):
            extra = visible & missing
            print(angle, int(extra[needed].sum()), int(extra[cap].sum()),
                  int((missing & ~visible)[cap].sum()))


def next_step(volume, start, scene):
    """Extra voxels required when the start cell advances one index in +X."""
    space = CertifiedSpace(volume, .55 + .10)
    index = np.array(volume.index(start))
    offsets = np.indices(volume.voxels.shape).reshape(3,-1).T - index
    before = np.linalg.norm(offsets*volume.step, axis=1) <= space.limit
    after = np.linalg.norm((offsets-[1,0,0])*volume.step, axis=1) <= space.limit
    cap = offsets[after & ~before]
    pitch_sweep(volume, start, tuple((offsets[before]+index).T), tuple((cap+index).T), scene)
    states = volume.voxels[tuple((cap+index).T)]
    print('new cells for +X: axis total free unknown occupied')
    # Assign ties to X then Y. Directions are local NED, not body coordinates.
    axes = np.argmax(abs(cap), axis=1)
    directions = 2*axes + (cap[np.arange(len(cap)), axes] < 0)
    for i, name in enumerate(('+X', '-X', '+Y', '-Y', '+Z', '-Z')):
        subset = states[directions == i]
        if len(subset):
            print(name, len(subset), int(sum(subset == FREE)),
                  int(sum(subset == UNKNOWN)), int(sum(subset == OCCUPIED)))


CASES = [(r, 0.) for r in (0., .55, .85, .90, 1., 1.1, 1.2, 1.3, 1.4, 1.5)]
CASES += [(1., .3), (1., .5), (1., .6)]


def study(volume, start, goal, cases=CASES):
    # Strict containment: the complete voxel must lie inside the hypothetical
    # inspected ball or capsule. Keep measured obstacles and the mapper's three-cell guard.
    grid = volume.voxels
    centers = volume.origin + (np.indices(grid.shape).transpose(1,2,3,0) + .5) * volume.step
    guard = maximum_filter(grid == OCCUPIED, size=7)
    for radius, length in cases:
        # Distance of the farthest corner to the segment [start, start+length*X].
        delta = centers - start
        far = abs(delta) + volume.step/2
        far[...,0] = np.maximum(0, abs(delta[...,0] - length/2) + (volume.step-length)/2)
        distance = np.linalg.norm(far, axis=-1)
        copy = Volume(grid, volume.origin, volume.step, 'local_ned')
        mask = (grid == UNKNOWN) & ~guard & (distance <= radius)
        copy.voxels[mask] = FREE
        planner = UnknownGoal(goal, tracking_margin=.10)
        status, path = planner.plan(copy, start)
        space = CertifiedSpace(copy, planner.clearance)
        forward = 0
        for i in range(1, 11):
            if not space.edge_free(start, start + [i * .1, 0., 0.]):
                break
            forward = i
        reach = 0.
        if space.contains(start):
            components, _ = label(space.safe)
            cells = np.argwhere(components == components[volume.index(start)])
            points = volume.origin + (cells + .5) * volume.step
            reach = np.linalg.norm(points - start, axis=1).max()
        yield radius, length, int(mask.sum()), planner.coverage, forward, reach, status, path


def check_alignment():
    """Vary the sub-voxel start in otherwise unknown water. Never use truth."""
    volume = Volume(np.full((37, 31, 31), UNKNOWN), (-1.5,)*3, .1, 'local_ned')
    cases = [(1.2, 0.), (1.3, 0.), (1., .5), (1., .6)]
    counts = {case: [] for case in cases}
    for index in np.ndindex(4, 4, 4):
        start = (np.array(index) + .5) * .025
        goal = start[:2] + [2., 0.]
        for radius, length, _, _, steps, _, status, _ in study(volume, start, goal, cases):
            counts[radius, length].append((status == 'frontier', steps))
    print('synthetic alignment: radius length plans/64 min_steps max_steps')
    for case, rows in counts.items():
        passed, steps = zip(*rows)
        print(*case, sum(passed), min(steps), max(steps))


if __name__ == '__main__':
    with np.load(sys.argv[1], allow_pickle=False) as data:
        volume = Volume(data['voxels'], data['origin'], float(data['step']), str(data['frame']))
        start, goal = data['start'], data['goal']
        print('local NED', start, 'goal', goal, 'stamp', int(data['stamp']))
        next_step(volume, start, Path(sys.argv[1]).parent/'config_snapshot/robot.scn')
        print('radius_m length_m added free/required forward_10cm_steps max_center_m status endpoint')
        for radius, length, added, coverage, forward, reach, status, path in study(volume, start, goal):
            if radius == 0:
                assert status == str(data['status'])
                assert (coverage['free'], coverage['total']) == (int(data['free']), int(data['total']))
            print(radius, length, added, f"{coverage['free']}/{coverage['total']}", forward,
                  round(reach, 3), status, np.round(path[-1],3) if path else '-')
    check_alignment()
