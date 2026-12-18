#!/usr/bin/env python3
"""Export a conservative local_ned planning volume as native OctoMap .ot/.bt and occupied PLY."""

import argparse
from hashlib import sha256
import json
import math
from pathlib import Path
import shlex
import subprocess
import sys
import sysconfig
from tempfile import TemporaryDirectory

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parent / 'stage4'))

from volume_planner import FREE, OCCUPIED, UNKNOWN, Volume

RUNTIME = HERE.parent / '.local/stage3-humble/root'
FLIP_TO_MAP = np.array((1., -1., -1.))


def digest(path):
    h = sha256()
    with path.open('rb') as f:
        for chunk in iter(lambda: f.read(1 << 20), b''):
            h.update(chunk)
    return h.hexdigest()


def build_tool(work, runtime, log):
    libraries = runtime/'usr/lib'/sysconfig.get_config_var('MULTIARCH')
    binary = work/'export_octomap_volume'
    command = ['g++', '-std=c++17', '-O2', '-Wall', '-Wextra',
               '-I', str(runtime/'usr/include'),
               str(HERE/'export_octomap_volume.cpp'),
               '-L', str(libraries), f'-Wl,-rpath,{libraries}',
               '-loctomap', '-loctomath', '-o', str(binary)]
    print(shlex.join(command), file=log, flush=True)
    subprocess.run(command, stdout=log, stderr=log, check=True)
    return binary


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('volume', type=Path)
    ap.add_argument('out', type=Path)
    ap.add_argument('--runtime', type=Path, default=RUNTIME)
    args = ap.parse_args()
    volume = Volume.read(args.volume.resolve())
    out = args.out.resolve()
    if out.exists() or out.with_name(out.name + '_failed').exists():
        raise SystemExit('choose a fresh output directory')
    runtime = args.runtime.resolve()
    out.mkdir(parents=True)
    try:
        observed = np.argwhere(volume.voxels != UNKNOWN)
        states = volume.voxels[tuple(observed.T)]
        centers_ned = volume.origin + (observed + .5) * volume.step
        centers_map = centers_ned * FLIP_TO_MAP
        # Preserve a deterministic row order (x, y, z) for reproducible output hashes.
        order = np.lexsort((centers_map[:, 2], centers_map[:, 1], centers_map[:, 0]))
        centers_map, states = centers_map[order], states[order]
        with TemporaryDirectory(prefix='export-planning-volume-') as folder:
            work = Path(folder)
            voxels_txt = work/'observed_voxels.txt'
            with voxels_txt.open('w') as stream:
                for (x, y, z), state in zip(centers_map, states):
                    stream.write(f'{x:.9f} {y:.9f} {z:.9f} {int(state == OCCUPIED)}\n')
            log_path = out/'run.log'
            with log_path.open('x') as log:
                binary = build_tool(work, runtime, log)
                prefix = out/'final_fused_map'
                command = [str(binary), format(volume.step, '.17g'), str(prefix), str(voxels_txt)]
                print(shlex.join(command), file=log, flush=True)
                result = subprocess.run(command, stdout=subprocess.PIPE, stderr=log,
                                        text=True, check=True)
                print(result.stdout, file=log)
        stats = json.loads(result.stdout)
        files = {}
        for name in ('final_fused_map.ot', 'final_fused_map.bt', 'final_fused_map_occupied.ply'):
            path = out/name
            if not path.is_file() or not path.stat().st_size:
                raise RuntimeError(f'missing or empty export {path}')
            files[name] = dict(bytes=path.stat().st_size, sha256=digest(path))
        summary = dict(
            source_volume=str(args.volume.resolve()),
            source_frame='local_ned (north,east,depth)',
            output_frame='stage3_map (XYZ, Z up); map = (north, -east, -depth)',
            resolution_m=volume.step,
            input_counts=dict(free=int((volume.voxels == FREE).sum()),
                              occupied=int((volume.voxels == OCCUPIED).sum()),
                              unknown=int((volume.voxels == UNKNOWN).sum())),
            stats=stats, files=files,
            scope='formal map export of the conservative multi-run FLS-fused volume; occupied voxel centers only in PLY',
        )
        (out/'summary.json').write_text(json.dumps(summary, indent=2, allow_nan=False) + '\n')
        print(json.dumps(summary, indent=2, allow_nan=False))
    except Exception:
        failed = out.with_name(out.name + '_failed')
        if out.exists() and not failed.exists():
            out.rename(failed)
        raise


if __name__ == '__main__':
    main()
