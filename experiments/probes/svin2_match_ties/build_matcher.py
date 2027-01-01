"""Rebuild one member of the isolated OKVIS matcher library and run its regression."""
from pathlib import Path
import shlex
import shutil
import subprocess

out = Path('/out')
built = Path('.local/okvis-optimized/build/okvis/okvis_matcher')
flags = built / 'CMakeFiles/okvis_matcher.dir/flags.make'
options = {k: shlex.split(v) for k, v in
           (line.split(' = ', 1) for line in flags.read_text().splitlines()
            if line.startswith('CXX_'))}
compile_cmd = ['/usr/bin/c++', *options['CXX_DEFINES'],
               '-I.local/sched-deps/root/usr/include', '-I.local/stage3-humble/root/usr/include',
               *options['CXX_INCLUDES'], *options['CXX_FLAGS']]
obj = out / 'DenseMatcher.cpp.o'
subprocess.run([*compile_cmd, '-c', out / 'DenseMatcher.cpp', '-o', obj], check=True)
lib = 'libokvis_matcher.a'
shutil.copyfile(built / lib, out / lib)
subprocess.run(['ar', 'rs', out / lib, obj], check=True)
for name in subprocess.check_output(['ar', 't', built / lib], text=True).split():
    before = subprocess.check_output(['ar', 'p', built / lib, name])
    after = subprocess.check_output(['ar', 'p', out / lib, name])
    if (before != after) != (name == obj.name):
        raise RuntimeError('Unexpected archive change in ' + name)

test = Path(__file__).with_name('test_matcher.cpp')
subprocess.run([*compile_cmd, '-UNDEBUG', test, out / lib, '-lpthread',
                '-L.local/sched-deps/root/usr/lib/x86_64-linux-gnu', '-lglog', '-lgflags',
                '-o', out / 'test_matcher'], check=True)
subprocess.run([out / 'test_matcher'], check=True)
print('Matcher tie and displacement tests passed')
