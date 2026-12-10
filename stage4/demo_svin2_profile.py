"""Bound native SVIn2 workload for the clear-water 720p demo, not production tuning."""

import json
import re
from pathlib import Path


LIMITS = {'numKeyframes': (5, 3), 'maxIterations': (10, 4), 'maxNoKeypoints': (400, 160)}


def pending_pose_notice(status, now, epoch, last_pose, has_pose, max_age):
    """Only a new, valid router notice awaiting its separate odom callback qualifies."""
    stamp = status.get('source_ns')
    return (type(stamp) is int and stamp > 0 and type(last_pose) is int and stamp > last_pose
            and 0 <= now-stamp <= max_age and not has_pose
            and isinstance(epoch, str) and bool(epoch) and status.get('clock_map_id') == epoch
            and status.get('feedback_source') == 'svin2' and status.get('truth_comparison') is False
            and status.get('horizontal_valid') is True and status.get('time_status') == 'valid'
            and status.get('reason') == 'selected_source_admitted')


def apply_svin2_demo_budget(config: Path, *, iteration_limit: int = 4, keyframe_limit: int = 3,
                            keypoint_limit: int = 160, half_estimator: bool = False):
    if iteration_limit not in (2, 4):
        raise ValueError('expected the B0 demo budget of 2 or 4 optimization iterations')
    if keyframe_limit not in (2, 3):
        raise ValueError('expected the clear-water diagnostic limit of 2 or 3 keyframes')
    if keypoint_limit not in (120, 160):
        raise ValueError('expected the clear-water diagnostic limit of 120 or 160 keypoints per eye')
    limits = dict(LIMITS)
    limits['numKeyframes'] = (LIMITS['numKeyframes'][0], keyframe_limit)
    limits['maxNoKeypoints'] = (LIMITS['maxNoKeypoints'][0], keypoint_limit)
    if iteration_limit == 2:
        limits.update(minIterations=(3, 2), maxIterations=(10, 2))
    path = config / 'svin2-application.yaml'
    text = path.read_text()
    width,height,ratio = (640,360,.5) if half_estimator else (1280,720,1.)
    if (len(re.findall(rf'^\s*image_dimension:\s*\[{width}, {height}\]\s*$', text, re.M)) != 2
            or not re.search(rf'^resizeFactor: {re.escape(str(ratio))}$', text, re.M)):
        raise ValueError('the demo budget requires the configured B0 1280x720 raw estimator profile')
    for key, (before, after) in limits.items():
        text, count = re.subn(rf'^( *{key}: *){before}( *)$', rf'\g<1>{after}\2', text, flags=re.M)
        if count != 1:
            raise ValueError(f'locked SVIn2 B0 setting has changed: {key}')
    record = {'scope': 'B0 clear-water demo profiling only, not formal Table B',
              'raster': [width,height], 'raw_raster': [1280,720], 'resize_factor': ratio,
              'changes': {k: {'baseline': a, 'demo': b} for k, (a,b) in limits.items()},
              'reason': 'cloud native trace identified solve, marginalization and covariance above one 100ms frame budget'}
    with (config / 'demo_estimator_budget.json').open('x') as stream:
        json.dump(record, stream, indent=2)
        stream.write('\n')
    path.write_text(text)
