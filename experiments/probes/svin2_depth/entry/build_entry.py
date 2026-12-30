"""Executed in the same Humble/OKVIS toolchain as the original build."""
from pathlib import Path
import sys, subprocess, json
from concurrent.futures import ThreadPoolExecutor
root = Path.cwd()
sys.path.insert(0, str(root/'stage3/native_sonar'))
import build

out = root/'.local/okvis-echo-omni'
ob = root/'.local/okvis-optimized/build'
def compile_one(name):
    src = out/(name+'.cpp')
    obj = out/(src.name+'.o')
    marker = out/(name+'.done')
    key = build.sha(src)+build.sha(out/'entry.hpp')
    if not marker.exists() or marker.read_text()!=key or not obj.exists():
        print('Compiling', name, flush=True)
        lib = 'okvis_ceres' if name=='Estimator' else 'okvis_multisensor_processing'
        build.compile_cpp(src,obj,ob/f'okvis/{lib}/CMakeFiles/{lib}.dir/flags.make',out,
                          defs=('-UNDEBUG',) if name=='test' else ())
        marker.write_text(key)
    return obj

units = ['Estimator','ThreadedKFVio','solve','entry','test']
with ThreadPoolExecutor(max_workers=2) as pool:
    objects = list(pool.map(compile_one,[s for s in units if (out/(s+'.cpp')).exists()]))
if len(objects)!=len(units):
    print('partial compile')
    sys.exit(0)
subprocess.run(['c++','-o',out/'entry_test',*objects[2:],'-lopencv_core','-lopencv_video','-lopencv_imgproc'],check=True)
subprocess.run([out/'entry_test'],check=True)
subprocess.run(['ar','rs',out/'libokvis_ceres.a',objects[0]],check=True)
subprocess.run(['ar','rs',out/'libokvis_multisensor_processing.a',*objects[1:4]],check=True)
target = build.link_program(out,ob)
meta = json.loads((out/'build.json').read_text())
meta.update(sha256=build.sha(target), estimator_sha256=build.sha(out/'Estimator.cpp'),
            threaded_kfvio_sha256=build.sha(out/'ThreadedKFVio.cpp'),
            water_entry={k:build.sha(out/k) for k in ('entry.hpp','entry.cpp','solve.cpp')})
(out/'build.json').write_text(json.dumps(meta, indent=2)+'\n')
print(meta['sha256'])
