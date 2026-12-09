"""Run the pinned upstream FS2D adapter on two same-scale metric rasters."""

import json
import math
import os
from pathlib import Path
import subprocess
import time


UPSTREAM_COMMIT = 'b4d09497b4bc0ff5db1652f0261341c2a15662c8'
EXECUTABLE = Path(__file__).resolve().parents[1]/'.local/fs2d-build/fs2d_upstream_cli'


def run_pair(executable, reference_png, moved_png, out_dir):
    """Return competing peaks as centered moving-to-reference image transforms.

    Cartesian pixel axes are (column right, row down) and the center is (N/2,N/2).
    Correlation peaks/ranks are diagnostic scores, not covariance estimates.
    """
    out = Path(out_dir).resolve()
    out.mkdir(parents=True, exist_ok=False)
    output = out/'upstream_result.json'
    command = [str(Path(p).resolve()) for p in (executable, reference_png, moved_png, output)]
    t0 = time.monotonic()
    with (out/'run.log').open('x') as log:
        log.write(json.dumps(command)+'\n')
        log.flush()
        subprocess.run(command, check=True, stdout=log, stderr=subprocess.STDOUT,
                       env=dict(os.environ, OMP_NUM_THREADS='1'), timeout=90.)
    result = json.loads(output.read_text())
    candidates = result['candidates']
    for row in candidates:
        angle = row['angle_ref_to_moving_rad']
        x, y = row['translation_ref_to_moving_col_row_px']
        c, s = math.cos(angle), math.sin(angle)
        # OpenCV's positive image rotation is R(-angle) in column/row
        # coordinates. Invert that first-to-second transform at the center.
        row['moving_to_reference_xy_px'] = [-c*x+s*y, -s*x-c*y]
        row['moving_to_reference_yaw_rad'] = angle
    peaks = sorted((r['translation_correlation_peak'] for r in candidates), reverse=True)
    result['second_to_best_peak_ratio'] = peaks[1]/peaks[0] if len(peaks) > 1 else None
    result['wall_s'] = time.monotonic()-t0
    result['upstream_commit'] = UPSTREAM_COMMIT
    (out/'summary.json').write_text(json.dumps(result, indent=2)+'\n')
    return result
