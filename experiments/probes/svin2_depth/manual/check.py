"""In the isolated build container compare the actual C17 and manual archives."""
from pathlib import Path
import hashlib
import math
import shutil
import subprocess
import sys
import tempfile

HERE = Path(__file__).resolve().parent
ROOT = Path.cwd()
sys.path.insert(0, str(ROOT / 'stage3/native_sonar'))
import build


def native_test(candidate, name, module):
    obj = candidate / (name + '.cpp.o')
    obuild = ROOT / '.local/okvis-optimized/build'
    flags = obuild / f'okvis/{module}/CMakeFiles/{module}.dir/flags.make'
    build.compile_cpp(HERE / (name + '.cpp'), obj, flags, candidate)
    program = build.link_program(candidate, obuild, name)
    return subprocess.check_output([program])


def split_results(data):
    # Four graphs, three repeated evaluations each, two 6x6 output blocks.
    rows = data.splitlines(keepends=True)
    samples = 4 * 3 * 36
    if len(rows) != samples + 192:
        raise RuntimeError('Missing covariance or kernel test data')
    for offset in range(0, samples, 108):
        if rows[offset:offset+36] * 3 != rows[offset:offset+108]:
            raise RuntimeError('Unstable covariance at a fixed linearization point')
    values = [float.fromhex(x.decode('ascii')) for row in rows[:samples] for x in row.split()]
    if len(values) != samples * 2 or not all(math.isfinite(x) for x in values):
        raise RuntimeError('Invalid covariance')
    return values, b''.join(rows[samples:])


def compare(expected, actual):
    reference, kernel = split_results(expected)
    observed, candidate = split_results(actual)
    if kernel != candidate:
        raise RuntimeError('Inconsistent residual order, Jacobian or marginalization')
    print('C17 kernel results match', hashlib.sha256(kernel).hexdigest())
    absolute = max(abs(a - b) for a, b in zip(reference, observed))
    # Sparse QR may differ in its last bits across builds. Scale separately
    # for position and velocity, and for each graph, never by a unit floor.
    for offset in range(0, len(reference), 216):
        for axis in (0, 1):
            indices = range(offset + axis, offset + 216, 2)
            bound = 64 * sys.float_info.epsilon * max(abs(reference[k]) for k in indices)
            if any(abs(reference[k] - observed[k]) > bound for k in indices):
                raise RuntimeError('Covariance exceeds the roundoff bound')
    print('Covariance values', len(observed), 'maximum absolute difference', absolute)


if __name__ == '__main__':
    out = ROOT / '.local/okvis-echo-omni'
    base = Path('/reference')
    mounts = {row.split()[4] for row in Path('/proc/self/mountinfo').read_text().splitlines()}
    if str(out) not in mounts or not (out / '.c-experiment').is_file() or str(base) not in mounts:
        raise SystemExit('Requires separate candidate and read-only reference mounts')
    with tempfile.TemporaryDirectory() as tmp:
        work = Path(tmp)
        for archive in ('libokvis_ros_lib.a', 'libokvis_ceres.a', 'libokvis_multisensor_processing.a'):
            shutil.copyfile(base / archive, work / archive)
        shutil.copytree(base / 'include', work / 'include')
        subprocess.run(['c++', '-std=c++17', '-Wall', '-Wextra', '-Werror',
                        str(HERE / 'test_pair.cpp'), '-o', str(work / 'test_pair')], check=True)
        subprocess.run([work / 'test_pair'], check=True)
        subprocess.run([sys.executable, HERE / 'test_wait.py', out / 'wait_camera_exec.py'], check=True)
        expected = native_test(work, 'test_map', 'okvis_ceres')
        actual = native_test(out, 'test_map', 'okvis_ceres')
        compare(expected, actual)
        if (out / 'projection_cost.hpp').is_file():
            print(native_test(out, 'test_projection', 'okvis_ceres').decode().strip())
        if (out / 'supported_start.hpp').is_file():
            print(native_test(out, 'test_launch', 'okvis_multisensor_processing').decode().strip())
