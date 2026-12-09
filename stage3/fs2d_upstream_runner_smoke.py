"""Check actual FS2D axis signs and document its wall ambiguity."""

import argparse
import json
from pathlib import Path

import cv2
import numpy as np

from fs2d_upstream_runner import EXECUTABLE, run_pair


def register(out, ref, moved):
    out.mkdir()
    assert cv2.imwrite(str(out/'reference.png'), ref)
    assert cv2.imwrite(str(out/'moving.png'), moved)
    result = run_pair(EXECUTABLE, out/'reference.png', out/'moving.png', out/'fs2d')
    return result['candidates'][result['best_index']], result


def run(out):
    out.mkdir()
    rows = []
    for n, angle, translation in [(64, 0., (5,-3)), (64, 11.25, (3,1)),
                                  (128, 5.625, (-7,4)), (256, 5.625, (12,-7))]:
        image = np.zeros((n,n), dtype='uint8')
        def point(x, y):
            return round(x*n/128), round(y*n/128)
        cv2.line(image, point(26,25), point(100,40), 235, max(1,n//64))
        cv2.line(image, point(55,80), point(95,72), 185, max(1,n//64))
        cv2.circle(image, point(67,56), max(1,n//30), 255, -1)
        cv2.rectangle(image, point(33,60), point(46,69), 87, -1)
        cv2.ellipse(image, point(41,93), point(12,4), -18, 0, 360, 135, -1)
        transform = cv2.getRotationMatrix2D((n/2,n/2), angle, 1.)
        transform[:,2] += translation
        best, result = register(out/f'known_{n}_{angle}', image, cv2.warpAffine(image,transform,(n,n)))
        expected = cv2.invertAffineTransform(transform)@np.array([n/2,n/2,1.])-n/2
        error = np.linalg.norm(np.array(best['moving_to_reference_xy_px'])-expected)
        yaw_error = abs(best['moving_to_reference_yaw_rad']-np.radians(angle))
        assert error < 1.1 and yaw_error < .001, (error, yaw_error)
        rows.append(dict(n=n, expected_xy_px=expected.tolist(), xy_error_px=float(error),
                         yaw_error_deg=float(np.degrees(yaw_error)), runtime_s=result['wall_s'],
                         best=best, second_to_best_peak_ratio=result['second_to_best_peak_ratio']))

    # A wall that extends through the raster has exactly no along-wall
    # translation information. The two observations are identical although
    # the second virtual trajectory has changed along-wall displacement.
    wall = np.zeros((128,128), dtype='uint8')
    wall[:,51:54] = [100,240,90]
    moved0 = np.roll(wall, 5, axis=1)
    moved1 = np.roll(moved0, 13, axis=0)
    assert np.array_equal(moved0,moved1)
    best, result = register(out/'ideal_wall', wall, moved1)
    report = dict(known_rigid=rows, ideal_wall=dict(
        two_along_wall_displacements_px=[0,13], identical_raster=True,
        measured_candidate=best, second_to_best_peak_ratio=result['second_to_best_peak_ratio'],
        interpretation='along-wall shift is unobservable regardless of selected peak'))
    (out/'summary.json').write_text(json.dumps(report,indent=2)+'\n')
    print(json.dumps(report,indent=2))


if __name__ == '__main__':
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('output',type=Path)
    run(cli.parse_args().output)
