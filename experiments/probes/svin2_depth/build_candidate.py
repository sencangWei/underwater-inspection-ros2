"""Build only in a container with a dedicated candidate directory mounted over the output."""
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile

HERE = Path(__file__).resolve().parent
ROOT = Path.cwd()
sys.path.insert(0, str(ROOT / 'stage3/native_sonar'))
import build


def overlay(generator, name):
    def generate(source):
        with tempfile.TemporaryDirectory() as tmp:
            f = Path(tmp) / name
            f.write_text(generator(source))
            subprocess.run(['patch', '--batch', '--fuzz=0', str(f), str(HERE / (name + '.patch'))],
                           check=True)
            return f.read_text()
    return generate


if __name__ == '__main__':
    out = ROOT / '.local/okvis-echo-omni'
    mounts = {l.split()[4] for l in Path("/proc/self/mountinfo").read_text().splitlines()}
    if str(out) not in mounts or not (out / '.c-experiment').is_file():
        raise SystemExit('Requires a separate candidate mount with .c-experiment marker')
    shutil.copyfile(HERE / 'depth.hpp', out / 'depth.hpp')
    build.patch_estimator = overlay(build.patch_estimator, 'Estimator.cpp')
    build.patch_threaded = overlay(build.patch_threaded, 'ThreadedKFVio.cpp')
    build.build()
