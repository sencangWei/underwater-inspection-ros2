"""Isolate one Ceres solve thread on the verified all-ransac estimator."""
import difflib
import json
import os
from pathlib import Path
import re
import shlex
import shutil
import subprocess
import sys

from build_seed import ROOT, BASE, BUILD, HERE, LIB, CERES, sha, members
from check_all_ransac import inspect

MODULE = Path('okvis/okvis_multisensor_processing')
ARCH = MODULE/'libokvis_multisensor_processing.a'
SOURCE = BASE/'src/okvis_ros'/MODULE/'src/ThreadedKFVio.cpp'
FLAGS = BUILD/MODULE/'CMakeFiles/okvis_multisensor_processing.dir/flags.make'
PARENT = HERE/'all-ransac.json'
PRIORITY = ['ionice','-c3','nice','-n19']


def patch(source):
    anchor = 'estimator_.optimize(parameters_.optimization.max_iterations, 2, false);'
    if source.count(anchor)!=1:
        raise ValueError('unexpected solve call')
    return source.replace(anchor,anchor.replace(', 2,',', 1,'))


def thread_site(binary, threads):
    lines = subprocess.check_output(
        ['objdump','-d','--disassemble=_ZN5okvis13ThreadedKFVio16optimizationLoopEv',binary],
        text=True).splitlines()
    call, = [i for i,s in enumerate(lines) if 'call' in s and 'Estimator8optimizeEmmb>' in s]
    register = next(s for s in reversed(lines[:call]) if s.endswith(',%edx'))
    if not re.search(r'mov\s+\$0x'+str(threads)+',%edx',register):
        raise ValueError('unexpected Ceres thread argument')
    return [register,lines[call]]


def build(out):
    priority = subprocess.check_output(['ionice','-p',str(os.getpid())],text=True).strip()
    if priority!='idle' or os.nice(0)!=19:
        raise ValueError('launch via ionice -c3 nice -n19')
    if out.parent != ROOT/'.local' or not out.name.startswith('seed24-solve-'):
        raise ValueError('expected a fresh .local/seed24-solve-* folder')
    proof = json.loads(PARENT.read_text())
    parent = Path(proof['candidate'])
    commands = parent.parent/'commands.json'
    frontend = parent.parent/LIB.name
    qr = Path(proof['trial17']).parent/CERES.name
    original = BUILD/ARCH
    before = dict(proof['unchanged_inputs'])
    before.update({str(p):sha(p) for p in [SOURCE,FLAGS,PARENT,parent,commands,frontend,qr,original]})
    if (not proof['passed'] or sha(parent)!=proof['candidate_sha256'] or
            sha(commands)!=proof['commands_sha256'] or sha(qr)!=proof['qr_archive_sha256'] or
            members(frontend)['Frontend.cpp.o']!=proof['frontend_object_sha256'] or
            any(sha(Path(p))!=h for p,h in before.items())):
        raise ValueError('parent verification failed')
    source = SOURCE.read_text()
    candidate = patch(source)
    out.mkdir()
    os.environ['TMPDIR'] = str(out)
    cpp, obj = out/SOURCE.name, out/(SOURCE.name+'.o')
    binary, archive = out/'okvis_node',out/ARCH.name
    cpp.write_text(candidate)
    diff = ''.join(difflib.unified_diff(source.splitlines(True),candidate.splitlines(True),
                                       'a/'+SOURCE.name,'b/'+SOURCE.name))
    (out/'solve1.patch').write_text(diff)
    shutil.copy2(original,archive)
    link = json.loads(commands.read_text())[-1]
    if (link.count(str(ARCH))!=1 or link.count(str(parent))!=1 or
            link.count(str(frontend))!=2 or link.count(str(qr))!=2):
        raise ValueError('link layout changed')
    flags = [arg for line in FLAGS.read_text().splitlines()
             if line.startswith(('CXX_DEFINES = ', 'CXX_INCLUDES = ', 'CXX_FLAGS = '))
             for arg in shlex.split(line.split(' = ',1)[1])]
    candidate_link = [str(archive) if token==str(ARCH) else str(binary)
                      if token==str(parent) else token for token in link]
    control_link = [str(out/'baseline_relink') if token==str(parent) else token for token in link]
    plan = [PRIORITY+command for command in [
        [link[0],*flags,'-ffile-prefix-map='+str(out)+'='+str(SOURCE.parent),
         '-MD','-MF',str(out/'deps.d'),'-c',str(cpp),'-o',str(obj)],
        ['ar','r',str(archive),str(obj)],['ranlib',str(archive)],candidate_link,control_link]]
    (out/'commands.json').write_text(json.dumps(plan,indent=2)+'\n')
    with (out/'build.log').open('x') as log:
        for cmd in plan:
            subprocess.run(cmd,stdout=log,stderr=subprocess.STDOUT,cwd=BUILD,check=True)
    left,right = members(original),members(archive)
    changed = [k for k in left if left[k]!=right[k]]
    if (left.keys()!=right.keys() or changed!=[obj.name] or sha(obj)!=right[obj.name]
            or sha(out/'baseline_relink')!=sha(parent) or sha(binary)==sha(parent)
            or any(sha(Path(p))!=h for p,h in before.items())):
        raise ValueError('unexpected change to parent or candidate')
    result = dict(passed=True,candidate=str(binary),candidate_sha256=sha(binary),
                  parent=str(parent),parent_sha256=sha(parent),
                  parent_relink_sha256=sha(out/'baseline_relink'),
                  trial17=proof['trial17'],trial17_sha256=proof['trial17_sha256'],
                  qr_archive_sha256=sha(qr),qr_object_sha256=proof['qr_object_sha256'],
                  frontend_object_sha256=proof['frontend_object_sha256'],
                  frontend_archive_sha256=sha(frontend),fixed_seed=proof['fixed_seed'],
                  pair_changed_members=changed, original_object_sha256=left[obj.name],
                  solve1_object_sha256=sha(obj), environment=proof['environment'],
                  parent_thread_call=thread_site(parent,2),candidate_thread_call=thread_site(binary,1),
                  ransac_checks=inspect(binary,True),unchanged_inputs=before,
                  patch_sha256=sha(out/'solve1.patch'), commands_sha256=sha(out/'commands.json'),
                  nice=os.nice(0),ionice=priority,solve_threads=1,
                  scope='All-ransac frontend unchanged. Only Ceres solve threads 2 to 1. Build only.')
    (out/'build_provenance.json').write_text(json.dumps(result,indent=2)+'\n')
    print(binary,sha(binary))


if __name__ == '__main__':
    build(Path(sys.argv[1]).resolve())
