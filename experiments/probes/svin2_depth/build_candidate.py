"""Build only in a container with a dedicated candidate directory mounted over the output."""
from pathlib import Path
import argparse
import shutil
import subprocess
import sys
import tempfile

HERE = Path(__file__).resolve().parent
ROOT = Path.cwd()
sys.path.insert(0, str(ROOT / 'stage3/native_sonar'))
import build


def overlay(generator, name, directory=HERE):
    def generate(source):
        with tempfile.TemporaryDirectory() as tmp:
            f = Path(tmp) / name
            f.write_text(generator(source))
            subprocess.run(['patch', '--batch', '--fuzz=0', str(f), str(directory / (name + '.patch'))],
                           check=True)
            return f.read_text()
    return generate


MANUAL = HERE / 'manual'


def manual_ceres(ceres, header, out):
    # All compilation units see the same generated Map.hpp. Do not modify the
    # acceptance checkout or replace the C17 archive in place.
    def apply(source, target):
        target.write_text(overlay(Path.read_text, source.name, MANUAL)(source))
        return target

    apply(header, header)
    # The pre-camera interval and the VIO use the same stationarity vetoes.
    stationary = Path('include/okvis/StationaryStartup.hpp')
    shutil.copyfile(ceres.parent / 'okvis_multisensor_processing' / stationary, out / stationary)
    apply(ROOT / 'scripts/handoff/wait_camera_exec.py', out / 'wait_camera_exec.py')
    estimator = Path('include/okvis/Estimator.hpp')
    apply(ceres / estimator, out / estimator)
    covariance = out / 'stage2_square_root_covariance.hpp'
    # C17 compiles Map.cpp in the acceptance tree. Its quoted #include
    # selects the sibling sparse-QR header, even with -iquote pointing at
    # the generated directory. Preserve that choice after moving Map.cpp.
    apply(ceres / 'src' / covariance.name, covariance)
    return [apply(ceres / 'src' / name, out / name)
            for name in ('Map.cpp', 'MarginalizationError.cpp')]


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--manual', action='store_true', help='build the separate 10 Hz manual SLAM candidate')
    args = parser.parse_args()
    out = ROOT / '.local/okvis-echo-omni'
    mounts = {l.split()[4] for l in Path("/proc/self/mountinfo").read_text().splitlines()}
    if str(out) not in mounts or not (out / '.c-experiment').is_file():
        raise SystemExit('Requires a separate candidate mount with .c-experiment marker')
    if args.manual and any(p.name != '.c-experiment' for p in out.iterdir()):
        raise SystemExit('Use a fresh directory for the manual candidate')
    shutil.copyfile(HERE / 'depth.hpp', out / 'depth.hpp')
    build.patch_estimator = overlay(build.patch_estimator, 'Estimator.cpp')
    build.patch_threaded = overlay(build.patch_threaded, 'ThreadedKFVio.cpp')
    if args.manual:
        for header in MANUAL.glob('*.hpp'):
            shutil.copyfile(header, out / header.name)
        build.patch_subscriber = overlay(build.patch_subscriber, 'Subscriber.cpp', MANUAL)
        build.patch_estimator = overlay(build.patch_estimator, 'Estimator.cpp', MANUAL)
        build.patch_threaded = overlay(build.patch_threaded, 'ThreadedKFVio.cpp', MANUAL)
        build.build(ceres_overlay=manual_ceres)
    else:
        build.build()
