"""Rebuild only the frontend object in the isolated matcher candidate."""
import shlex
import subprocess
from pathlib import Path

root = Path.cwd() / '.local'
out = Path('/out')
flags = root / 'okvis-optimized/build/okvis/okvis_frontend/CMakeFiles/okvis_frontend.dir/flags.make'
options = {k: shlex.split(v) for k, v in
           (line.split(' = ', 1) for line in flags.read_text().splitlines()
            if line.startswith('CXX_'))}
obj = out / 'Frontend.cpp.o'
subprocess.run(['/usr/bin/c++', *options['CXX_DEFINES'],
                '-I' + str(root / 'sched-deps/root/usr/include'),
                '-I' + str(root / 'stage3-humble/root/usr/include'),
                *options['CXX_INCLUDES'], *options['CXX_FLAGS'],
                '-c', out / 'Frontend.cpp', '-o', obj], check=True)
subprocess.run(['ar', 'rs', out / 'libokvis_frontend.a', obj], check=True)
