from pathlib import Path
import hashlib
import subprocess
import sys

root = Path.cwd()
sys.path.insert(0, str(root/'stage3/native_sonar'))
import build as compiler

out = root/'.local/okvis-echo-omni'
src = out/'Estimator.cpp'
s = src.read_text()
assert hashlib.sha256(s.encode()).hexdigest() == '834b2d7672d7ae7ae2a8f467a29869db2f25bfd89f938973e8bcd81edd3dc435'
assert s.count('  mapPtr_->solve();') == 1
src.write_text(s.replace('  mapPtr_->solve();', Path('/obs/observe.inc').read_text()))
ob = root/'.local/okvis-optimized/build'
obj = out/'Estimator.cpp.o'
compiler.compile_cpp(src, obj, ob/'okvis/okvis_ceres/CMakeFiles/okvis_ceres.dir/flags.make', out)
subprocess.run(['ar', 'rs', out/'libokvis_ceres.a', obj], check=True)
exe = compiler.link_program(out, ob)
assert b'[M14_OBS]' in exe.read_bytes()
print('probe', compiler.sha(exe))
