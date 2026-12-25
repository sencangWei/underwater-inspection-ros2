"""Compare surveyed surface coverage offline, without merging the two maps."""
import sys as _sys
from pathlib import Path as _Path
_ROOT = _Path(__file__).resolve().parents[1]
for _p in (_ROOT / 'tools' / 'score', _ROOT / 'tools' / 'plot'):
    if str(_p) not in _sys.path:
        _sys.path.insert(0, str(_p))

import argparse
import json
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree

from local_mapping_odom import FLIP, ODOM
from score_b0_clouds import truth_poses
from score_surface_reconstruction import (
    BOX_ROI_MARGIN_M, PATCH_M, PILLAR_ROI_MARGIN_M, PILLAR_STEP_DEG, SUPPORT_M,
    camera_snapshots, observable, source_odometry, surface_targets, truth_at,
)


BOX_NORMALS = {'south': (-1, 0, 0), 'north': (1, 0, 0), 'west': (0, -1, 0), 'east': (0, 1, 0)}


def supported_mask(xyz, target, visible):
    """Original shell scorer's support rule, retaining stable reference indices."""
    center, dims, patches, _, cylinder = target
    if cylinder:
        radius, lo, hi = dims
        radial = np.linalg.norm(xyz[:, :2] - center[:2], axis=1)
        crop = (xyz[:, 2] >= lo) & (xyz[:, 2] <= hi) & (radial <= radius + PILLAR_ROI_MARGIN_M)
        residual = radial[crop] - radius
    else:
        local = xyz - center
        qp = np.abs(local[:, :2]) - dims[:2]
        crop = (np.abs(local[:, 2]) <= dims[2]) & (qp.max(axis=1) <= BOX_ROI_MARGIN_M)
        qp = qp[crop]
        residual = np.linalg.norm(np.maximum(qp, 0), axis=1) + np.minimum(np.max(qp, axis=1), 0)
    points = xyz[crop][np.abs(residual) <= SUPPORT_M]
    mask = np.zeros(len(patches), dtype=bool)
    if len(points) and visible.any():
        mask[visible] = np.isfinite(cKDTree(points).query(patches[visible], distance_upper_bound=SUPPORT_M)[0])
    return mask


def depth_range(patches, mask):
    depths = np.unique(np.round(patches[mask, 2], 6))
    return dict(min_m=float(depths[0]), max_m=float(depths[-1]), span_m=round(float(np.ptp(depths)), 6),
                distinct_rows=len(depths)) if len(depths) else dict(min_m=None, max_m=None, span_m=None, distinct_rows=0)


def compare_masks(old, new, patches, scope):
    old, new = old & scope, new & scope
    masks = dict(old=old, new=new, shared=old & new, old_only=old & ~new, new_only=new & ~old, union=old | new)
    return {
        name: dict(count=int(mask.sum()), patch_ids=np.flatnonzero(mask).tolist(), depth_ned=depth_range(patches, mask))
        for name, mask in masks.items()
    }


def compare_target(target, old, new, scope):
    patches = target[2]
    return dict(reference_patches=int(scope.sum()),
                potentially_visible=compare_masks(old[0], new[0], patches, scope),
                supported=compare_masks(old[1], new[1], patches, scope))


def read_survey(source, artifact):
    (db,) = (source/'raw').glob('*.db3')
    odometry = source_odometry(db)
    trajectory = truth_poses(db)
    with np.load(artifact, allow_pickle=False) as volume:
        xyz = volume['xyz']
        tick = int(volume['anchor_tick_ns'].item())
        if volume['frame'].item() != ODOM:
            raise ValueError(f'{artifact} must use the Stage 3 local FLU frame')
    if xyz.ndim != 2 or xyz.shape[1] != 3 or not np.isfinite(xyz).all():
        raise ValueError(f'{artifact} xyz must be finite Nx3')
    if tick not in odometry:
        raise ValueError(f'{artifact} anchor must be an exact admitted odometry tick in {source.name}')
    ref_rotation, ref_center = truth_at(trajectory, tick)
    local_rotation, local_center = odometry[tick]
    world_from_local = ref_rotation * FLIP.inv() * local_rotation.inv()
    world_xyz = world_from_local.apply(xyz-local_center) + ref_center
    scene = source/'config_snapshot'
    snapshots = camera_snapshots(db, scene/'robot.scn', trajectory, odometry)
    if not snapshots:
        raise ValueError(f'{source.name} contains no admitted stereo calibration pairs')
    targets = surface_targets(scene/'world.scn')
    masks = {}
    for name, target in targets.items():
        visible = observable(target[2], target[3], snapshots)
        masks[name] = visible, supported_mask(world_xyz, target, visible)
    meta = dict(source=source.name, artifact=str(artifact), anchor_tick_ns=tick,
                stereo_calibration_pose_pairs=len(snapshots), vertices=len(xyz))
    return targets, masks, meta


def equal_reference(old, new):
    return (old.keys() == new.keys() and all(
        left[-1] == right[-1] and all(np.array_equal(a, b) for a, b in zip(left[:-1], right[:-1]))
        for left, right in ((old[name], new[name]) for name in old)
    ))


def compare_surveys(old_source, old_map, new_source, new_map):
    targets, old, old_meta = read_survey(old_source, old_map)
    new_targets, new, new_meta = read_survey(new_source, new_map)
    if not equal_reference(targets, new_targets):
        raise ValueError('compare only surveys with identical evaluated structures and reference patches')
    report = dict(old=old_meta, new=new_meta, support_tolerance_m=SUPPORT_M, depth_row_step_m=PATCH_M,
                  pillar_azimuth_step_deg=PILLAR_STEP_DEG, targets={},
                  truth_use='two separate one-pose anchors and observability scoring only; no combined map',
                  patch_ids='zero-based fixed reference patch indices, local to each target; box sides only',
                  visibility='both same-stamp calibrated camera frusta and front-face condition at any admitted tick; no occlusion, texture, or lighting test',
                  supported='potentially visible patch with an independently reconstructed same-survey vertex within 0.15 m after the original surface-band gate',
                  vertical_span='depth of covered reference patch centres in NED, down positive; span is an envelope, not continuous coverage')
    for name, target in targets.items():
        entry = compare_target(target, old[name], new[name], np.ones(len(target[2]), dtype=bool))
        if name == 'storage_crate':
            entry['faces'] = {face: compare_target(target, old[name], new[name], np.all(target[3] == normal, axis=1))
                              for face, normal in BOX_NORMALS.items()}
        report['targets'][name] = entry
    return report


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('old_source', type=Path)
    ap.add_argument('old_map', type=Path)
    ap.add_argument('new_source', type=Path)
    ap.add_argument('new_map', type=Path)
    ap.add_argument('--output', type=Path)
    args = ap.parse_args()
    report = compare_surveys(*(p.resolve() for p in (args.old_source, args.old_map, args.new_source, args.new_map)))
    payload = json.dumps(report, indent=2, allow_nan=False)+'\n'
    if args.output:
        with args.output.open('x') as out:
            out.write(payload)
        print(f'Saved fixed-reference coverage comparison to {args.output}')
    else:
        print(payload, end='')


if __name__ == '__main__':
    main()
