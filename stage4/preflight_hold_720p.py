"""Check the local runtime and OpenGL renderer for the native 720p B0 smoke."""

import argparse
import json
import os
from pathlib import Path
import subprocess

from run_b0_hold_smoke import PHASE2, ROOT, verified_full_qr
from probe_hold_sdl_opengl import probe as sdl_probe


CLOCK = ROOT / '.local/stage2-sample-clock'
NATIVE = ROOT / '.local/stage2-svin2-acceptance/install/lib/okvis_ros/okvis_node'
SIM = CLOCK / 'bridge-install/lib/stonefish_ros2/stonefish_simulator'
NATIVE_LIBS = ROOT / '.local/stage2-svin2-main/install-vendored-apps-metis-link/okvis_ros/lib'


def check(manifest, require_nvidia, renderer_probe='glx'):
    problems = []
    files = (
        Path('/opt/ros/humble/setup.bash'), ROOT / 'install/setup.bash',
        CLOCK / 'bridge-install/local_setup.bash', CLOCK / 'core-install/lib/libStonefish.so',
        ROOT / 'install/share/stonefish_control/config/bluerov2/hybrid_controller.yaml',
        ROOT / 'install/share/stonefish_description/data/robots/bluerov2/config/dynamics_params.yaml',
        PHASE2 / 'sim-intended-imu-density.yaml',
    )
    for file in files:
        if not file.is_file():
            problems.append(f'missing file: {file}')
    for folder in (NATIVE.parents[3] / 'build', NATIVE_LIBS):
        if not folder.is_dir():
            problems.append(f'missing native library directory: {folder}')
    for binary in (NATIVE, SIM):
        if not binary.is_file() or not os.access(binary, os.X_OK):
            problems.append(f'missing executable: {binary}')
    candidate = None
    try:
        candidate = verified_full_qr(manifest, NATIVE)
        if not os.access(candidate, os.X_OK):
            problems.append(f'QR candidate is not executable: {candidate}')
    except (OSError, ValueError, KeyError, TypeError) as err:
        problems.append(f'QR manifest {manifest}: {err}')

    if renderer_probe == 'sdl':
        probe = sdl_probe(require_nvidia=require_nvidia)
        problems.extend(probe['issues'])
        return dict(passed=not problems, issues=problems, display=os.environ.get('DISPLAY'),
                    require_nvidia=require_nvidia, opengl=probe.get('opengl'), renderer_probe='sdl',
                    qr_candidate=str(candidate) if candidate else None,
                    scope='Runtime paths, QR provenance and SDL OpenGL context. Not a timing test.')
    gl = {}
    try:
        probe = subprocess.run(['glxinfo', '-B'], text=True, capture_output=True, timeout=10)
        if probe.returncode:
            problems.append(f'OpenGL query failed: {probe.stderr.strip()}')
        for line in probe.stdout.splitlines():
            key, sep, value = line.partition(':')
            if sep and key in ('OpenGL vendor string', 'OpenGL renderer string'):
                gl[key] = value.strip()
        if len(gl) != 2:
            problems.append('OpenGL vendor and renderer could not both be verified')
        if require_nvidia and (not gl.get('OpenGL vendor string', '').casefold().startswith('nvidia')
                               or not gl.get('OpenGL renderer string')):
            problems.append('current OpenGL context is not on the NVIDIA driver')
    except (OSError, subprocess.TimeoutExpired) as err:
        problems.append(f'OpenGL query failed: {err}')
    return dict(passed=not problems, issues=problems, display=os.environ.get('DISPLAY'), renderer_probe='glx',
                require_nvidia=require_nvidia, opengl=gl, qr_candidate=str(candidate) if candidate else None,
                scope='Runtime paths, QR provenance and current GLX context. Not an execution or timing test.')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--qr-build', type=Path, required=True)
    parser.add_argument('--require-nvidia', action='store_true')
    parser.add_argument('--renderer-probe', choices=('glx','sdl'), default='glx',
                        help='use SDL with the same backend and libraries as Stonefish on headless EGL')
    parser.add_argument('--out', type=Path)
    args = parser.parse_args()
    result = check(args.qr_build, args.require_nvidia, args.renderer_probe)
    payload = json.dumps(result, indent=2) + '\n'
    if args.out:
        with args.out.open('x') as stream:
            stream.write(payload)
    print(payload, end='')
    return 0 if result['passed'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
